// SPDX-License-Identifier: MIT
//
// ESP-IDF continuous internal DAC audio output provider implementing
// lhal_if/v2/audio/output.h (for classic ESP32 GPIO 25 / 26 and ESP32-S2
// GPIO 17 / 18 internal 8-bit DAC speaker outputs).
//
// - Lazy DMA activation: dac_continuous_new_channels() / enable() run on
//   start(); disable() / del_channels() run on stop() and end(), driving the
//   DAC pin output LOW so idle speakers produce no buzz.
// - Accepts baseline S16_LE (1 or 2 channels). Stereo input is downmixed
//   (L + R) / 2 into the selected DAC channel; samples are shifted to unsigned
//   8-bit offset-binary ((s >> 8) + 128).
// - CAP_BUFFER_LEVEL is unset because ESP-IDF dac_continuous exposes no
//   writable-bytes query.
#ifndef LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_AUDIO_ESP_DAC_AUDIO_HPP_
#define LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_AUDIO_ESP_DAC_AUDIO_HPP_

#include "../../../../../hal/audio/detail.hpp"
#include "../../../../../hal/audio/pa_switch.hpp"
#include "../../../../../hal/gpio/gpio.hpp"
#include "../../../../../../../lhal_if/v2/audio/output.hpp"

#if defined(ESP_PLATFORM) && defined(__has_include)
#if __has_include(<driver/dac_continuous.h>) && __has_include(<soc/soc_caps.h>)
#include <soc/soc_caps.h>
#if defined(SOC_DAC_SUPPORTED) && SOC_DAC_SUPPORTED
#define LHAL_V2_HAS_ESP_DAC_AUDIO 1
#endif
#endif
#endif

#if defined(LHAL_V2_HAS_ESP_DAC_AUDIO)

#include <driver/dac_continuous.h>
#include <driver/gpio.h>
#include <esp_err.h>

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <cstdint>

namespace lhal::v2::variants::frameworks::espidf::audio {

struct EspDacAudioOutConfig {
    lhal_if_v2_audio_format_t default_format = {22050u, LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE, 1u, 0u};
    /// DAC channel: 0 = DAC_CHAN_0 (ESP32 GPIO 25 / S2 GPIO 17),
    /// 1 = DAC_CHAN_1 (ESP32 GPIO 26 / S2 GPIO 18).
    uint8_t dac_channel = 0u;
    uint32_t desc_num   = 4u;
    uint32_t buf_size   = 512u;
    /// Optional external PA switch sequenced on start()/stop().
    lhal::v2::audio::PaSwitchHandle pa_switch{};
    uint32_t pa_enable_delay_ms  = 0u;
    uint32_t pa_disable_delay_ms = 0u;
};

/// Synchronous 8-bit internal DAC audio output provider over ESP-IDF
/// `dac_continuous`.
class EspDacAudioOut {
public:
    EspDacAudioOut()                                 = default;
    EspDacAudioOut(const EspDacAudioOut&)            = delete;
    EspDacAudioOut& operator=(const EspDacAudioOut&) = delete;
    ~EspDacAudioOut()
    {
        end();
    }

    lhal_if_v2_status_t begin(const EspDacAudioOutConfig& cfg = {}) noexcept
    {
        if (!lhal::v2::audio::detail::isValidFormat(cfg.default_format) ||
            !lhal::v2::audio::detail::isBaselineS16Le(cfg.default_format) || cfg.dac_channel > 1u ||
            cfg.desc_num < 2u || cfg.buf_size < 32u || cfg.buf_size > 4092u) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        const bool active_or_pending = _running.load(std::memory_order_acquire) || _pending_pa_off ||
                                       _dac_handle != nullptr || _cross_task_deferred;
        if (active_or_pending && !lhal::v2::audio::detail::sameOwnerTask(_owner_task)) {
            return LHAL_IF_V2_INVALID_STATE;
        }
        end();
        if (_dac_handle != nullptr || _cross_task_deferred) {
            return LHAL_IF_V2_INVALID_STATE;
        }
        _cfg = cfg;
        _running.store(false, std::memory_order_release);
        _active_format  = {};
        _owner_task     = nullptr;
        _pa_enabled     = false;
        _pending_pa_off = false;
        _token          = lhal::v2::audio::nextToken();
        drivePinLow(_cfg.dac_channel);
        return LHAL_IF_V2_OK;
    }

    void end() noexcept
    {
        const uint64_t had_token     = _token;
        _token                       = 0u;
        const bool active_or_pending = _running.load(std::memory_order_acquire) || _pending_pa_off ||
                                       _dac_handle != nullptr || _cross_task_deferred;
        const bool cross_task = active_or_pending && !lhal::v2::audio::detail::sameOwnerTask(_owner_task);
        if (_pa_enabled && _cfg.pa_switch.valid()) {
            (void)_cfg.pa_switch.setEnabled(false);
            if (_cfg.pa_disable_delay_ms != 0u) {
                lhal::v2::runtime::delayMs(_cfg.pa_disable_delay_ms);
            }
            _pa_enabled = false;
        }
        if (cross_task) {
            _cross_task_deferred = true;
            _running.store(false, std::memory_order_release);
            _pending_pa_off = false;
            return;
        }
        releaseDac();
        if (had_token != 0u || _cross_task_deferred) {
            drivePinLow(_cfg.dac_channel);
        }
        _cross_task_deferred = false;
        _running.store(false, std::memory_order_release);
        _pending_pa_off = false;
        _owner_task     = nullptr;
        _active_format  = {};
    }

    lhal_if::v2::AudioOutHandle handle() noexcept
    {
        static constexpr lhal_if_v2_audio_out_ops_t kOps{
            &EspDacAudioOut::opGetInfo, &EspDacAudioOut::opStart,          &EspDacAudioOut::opStop,
            &EspDacAudioOut::opWrite,   &EspDacAudioOut::opWritableFrames, &EspDacAudioOut::opQueryExt};
        return lhal_if_v2_audio_out_handle_t{this, &kOps, _token};
    }

private:
    static constexpr size_t kStageBytes = 512u;

    static int dacGpioPin(uint8_t ch) noexcept
    {
#if defined(CONFIG_IDF_TARGET_ESP32)
        return (ch == 0u) ? 25 : 26;
#elif defined(CONFIG_IDF_TARGET_ESP32S2)
        return (ch == 0u) ? 17 : 18;
#else
        (void)ch;
        return -1;
#endif
    }

    static void drivePinLow(uint8_t ch) noexcept
    {
        const int pin = dacGpioPin(ch);
        if (pin >= 0) {
            const auto g = static_cast<gpio_num_t>(pin);
            (void)::gpio_reset_pin(g);
            (void)::gpio_set_level(g, 0);
            (void)::gpio_set_direction(g, GPIO_MODE_OUTPUT);
            (void)::gpio_set_level(g, 0);
        }
    }

    bool accepts(uint64_t token) const noexcept
    {
        return token != 0u && _token == token;
    }

    void releaseDac() noexcept
    {
        if (_dac_handle != nullptr) {
            if (_dac_enabled) {
                (void)::dac_continuous_disable(_dac_handle);
                _dac_enabled = false;
            }
            (void)::dac_continuous_del_channels(_dac_handle);
            _dac_handle = nullptr;
        }
    }

    static uint32_t timeoutUsToMs(uint32_t timeout_us) noexcept
    {
        if (timeout_us == 0u) {
            return 0u;
        }
        if (timeout_us == UINT32_MAX) {
            return UINT32_MAX;
        }
        constexpr uint64_t kMaxFiniteMs = 4000000u;
        uint64_t ms                     = (static_cast<uint64_t>(timeout_us) + 999u) / 1000u;
        if (ms > kMaxFiniteMs) {
            ms = kMaxFiniteMs;
        }
        return static_cast<uint32_t>(ms);
    }

    static lhal_if_v2_status_t opGetInfo(void* ctx, uint64_t token, lhal_if_v2_audio_info_t* out_info) noexcept
    {
        auto* self = static_cast<EspDacAudioOut*>(ctx);
        if (self == nullptr || !self->accepts(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (out_info == nullptr) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        *out_info                = {};
        out_info->default_format = self->_cfg.default_format;
        out_info->caps           = LHAL_IF_V2_AUDIO_CAP_NONE;
        out_info->state          = self->_running.load(std::memory_order_acquire) ? LHAL_IF_V2_AUDIO_STATE_RUNNING
                                                                                  : LHAL_IF_V2_AUDIO_STATE_STOPPED;
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t opStart(void* ctx, uint64_t token, const lhal_if_v2_audio_format_t* format) noexcept
    {
        auto* self = static_cast<EspDacAudioOut*>(ctx);
        if (self == nullptr || !self->accepts(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (format == nullptr || !lhal::v2::audio::detail::isValidFormat(*format)) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if (!lhal::v2::audio::detail::isBaselineS16Le(*format)) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        if (self->_running.load(std::memory_order_acquire) || self->_cross_task_deferred ||
            self->_dac_handle != nullptr) {
            return LHAL_IF_V2_INVALID_STATE;
        }
#if defined(CONFIG_IDF_TARGET_ESP32)
        // DAC_DIGI_CLK_SRC_DEFAULT on classic ESP32 supports >= 19.6 kHz;
        // return UNSUPPORTED rather than reconfiguring shared APLL.
        if (format->sample_rate_hz < 19600u) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
#endif
        if (self->_pending_pa_off) {
            if (!lhal::v2::audio::detail::sameOwnerTask(self->_owner_task)) {
                return LHAL_IF_V2_INVALID_STATE;
            }
            if (self->_pa_enabled && self->_cfg.pa_switch.valid()) {
                const auto pa_off = self->_cfg.pa_switch.setEnabled(false);
                if (pa_off != LHAL_IF_V2_OK && !lhal::v2::audio::detail::isPermanentPaError(pa_off)) {
                    return pa_off;
                }
                if (pa_off == LHAL_IF_V2_OK && self->_cfg.pa_disable_delay_ms != 0u) {
                    lhal::v2::runtime::delayMs(self->_cfg.pa_disable_delay_ms);
                }
                self->_pa_enabled = false;
            }
            self->_pending_pa_off = false;
            self->_owner_task     = nullptr;
            self->releaseDac();
            drivePinLow(self->_cfg.dac_channel);
        }

        dac_continuous_config_t dcfg{};
        dcfg.chan_mask = (self->_cfg.dac_channel == 0u) ? DAC_CHANNEL_MASK_CH0 : DAC_CHANNEL_MASK_CH1;
        dcfg.desc_num  = self->_cfg.desc_num;
        dcfg.buf_size  = self->_cfg.buf_size;
        dcfg.freq_hz   = format->sample_rate_hz;
        dcfg.offset    = 0;
        dcfg.clk_src   = DAC_DIGI_CLK_SRC_DEFAULT;
        dcfg.chan_mode = DAC_CHANNEL_MODE_SIMUL;

        esp_err_t err = ::dac_continuous_new_channels(&dcfg, &self->_dac_handle);
        if (err != ESP_OK) {
            self->_dac_handle = nullptr;
            drivePinLow(self->_cfg.dac_channel);
            return (err == ESP_ERR_INVALID_ARG) ? LHAL_IF_V2_INVALID_ARGUMENT : LHAL_IF_V2_OUT_OF_RESOURCE;
        }
        err = ::dac_continuous_enable(self->_dac_handle);
        if (err != ESP_OK) {
            self->releaseDac();
            drivePinLow(self->_cfg.dac_channel);
            return LHAL_IF_V2_IO_ERROR;
        }
        self->_dac_enabled = true;

        if (self->_cfg.pa_switch.valid()) {
            if (self->_cfg.pa_enable_delay_ms != 0u) {
                lhal::v2::runtime::delayMs(self->_cfg.pa_enable_delay_ms);
            }
            const auto pa_rc = self->_cfg.pa_switch.setEnabled(true);
            if (pa_rc != LHAL_IF_V2_OK) {
                const auto pa_off = self->_cfg.pa_switch.setEnabled(false);
                if (pa_off != LHAL_IF_V2_OK && !lhal::v2::audio::detail::isPermanentPaError(pa_off)) {
                    self->_pa_enabled     = true;
                    self->_pending_pa_off = true;
                    self->_owner_task     = lhal::v2::runtime::currentTaskId();
                    return pa_rc;
                }
                if (pa_off == LHAL_IF_V2_OK && self->_cfg.pa_disable_delay_ms != 0u) {
                    lhal::v2::runtime::delayMs(self->_cfg.pa_disable_delay_ms);
                }
                self->_pa_enabled = false;
                self->releaseDac();
                drivePinLow(self->_cfg.dac_channel);
                return pa_rc;
            }
            self->_pa_enabled = true;
        }

        self->_active_format  = *format;
        self->_pending_pa_off = false;
        self->_owner_task     = lhal::v2::runtime::currentTaskId();
        self->_running.store(true, std::memory_order_release);
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t opStop(void* ctx, uint64_t token, uint32_t flags, uint8_t* out_stopped) noexcept
    {
        if (out_stopped != nullptr) {
            *out_stopped = 0u;
        }
        auto* self = static_cast<EspDacAudioOut*>(ctx);
        if (self == nullptr || !self->accepts(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (flags != LHAL_IF_V2_AUDIO_STOP_NONE) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if (!self->_running.load(std::memory_order_acquire) ||
            !lhal::v2::audio::detail::sameOwnerTask(self->_owner_task)) {
            return LHAL_IF_V2_INVALID_STATE;
        }

        lhal_if_v2_status_t end_st = LHAL_IF_V2_OK;
        if (self->_pa_enabled && self->_cfg.pa_switch.valid()) {
            const auto pa_rc = self->_cfg.pa_switch.setEnabled(false);
            if (pa_rc != LHAL_IF_V2_OK) {
                if (!lhal::v2::audio::detail::isPermanentPaError(pa_rc)) {
                    self->_pending_pa_off = true;
                    return pa_rc;
                }
                end_st            = pa_rc;
                self->_pa_enabled = false;
            } else {
                self->_pa_enabled = false;
                if (self->_cfg.pa_disable_delay_ms != 0u) {
                    lhal::v2::runtime::delayMs(self->_cfg.pa_disable_delay_ms);
                }
            }
        }

        self->releaseDac();
        drivePinLow(self->_cfg.dac_channel);
        self->_active_format  = {};
        self->_pending_pa_off = false;
        self->_owner_task     = nullptr;
        self->_running.store(false, std::memory_order_release);
        if (out_stopped != nullptr) {
            *out_stopped = 1u;
        }
        return end_st;
    }

    static lhal_if_v2_status_t opWrite(void* ctx, uint64_t token, const void* frames, size_t frame_count,
                                       uint32_t timeout_us, size_t* out_frames) noexcept
    {
        if (out_frames != nullptr) {
            *out_frames = 0u;
        }
        auto* self = static_cast<EspDacAudioOut*>(ctx);
        if (self == nullptr || !self->accepts(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (!self->_running.load(std::memory_order_acquire) || self->_pending_pa_off ||
            !lhal::v2::audio::detail::sameOwnerTask(self->_owner_task)) {
            return LHAL_IF_V2_INVALID_STATE;
        }
        if (frame_count == 0u) {
            return LHAL_IF_V2_OK;
        }
        if (frames == nullptr) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        const size_t fb  = lhal_if_v2_audio_frame_bytes(&self->_active_format);
        size_t req_bytes = 0u;
        if (fb == 0u || lhal::v2::audio::detail::mulOverflow(frame_count, fb, req_bytes)) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        const size_t ch = self->_active_format.channels;
        const size_t n  = std::min<size_t>(frame_count, kStageBytes);
        const auto* raw = static_cast<const uint8_t*>(frames);
        for (size_t i = 0u; i < n; ++i) {
            const uint8_t* p0 = raw + (i * ch * 2u);
            const int16_t s0 =
                static_cast<int16_t>(static_cast<uint16_t>(p0[0]) | (static_cast<uint16_t>(p0[1]) << 8u));
            int32_t s = static_cast<int32_t>(s0);
            if (ch == 2u) {
                const uint8_t* p1 = p0 + 2u;
                const int16_t s1 =
                    static_cast<int16_t>(static_cast<uint16_t>(p1[0]) | (static_cast<uint16_t>(p1[1]) << 8u));
                s = (s + static_cast<int32_t>(s1)) / 2;
            }
            const int32_t u8 = ((s >> 8) + 128);
            self->_stage[i]  = static_cast<uint8_t>(std::clamp<int32_t>(u8, 0, 255));
        }

        const uint32_t wait_ms = timeoutUsToMs(timeout_us);
        size_t loaded          = 0u;
        const esp_err_t err =
            ::dac_continuous_write(self->_dac_handle, self->_stage, n, &loaded, static_cast<int>(wait_ms));
        if (err == ESP_ERR_TIMEOUT) {
            if (loaded > 0u) {
                if (out_frames != nullptr) {
                    *out_frames = loaded;
                }
                return LHAL_IF_V2_OK;
            }
            return (timeout_us == 0u) ? LHAL_IF_V2_WOULD_BLOCK : LHAL_IF_V2_TIMEOUT_ERROR;
        }
        if (err != ESP_OK) {
            return LHAL_IF_V2_IO_ERROR;
        }
        if (loaded == 0u) {
            return (timeout_us == 0u) ? LHAL_IF_V2_WOULD_BLOCK : LHAL_IF_V2_TIMEOUT_ERROR;
        }
        if (out_frames != nullptr) {
            *out_frames = loaded;
        }
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t opWritableFrames(void* ctx, uint64_t token, size_t* out_frames) noexcept
    {
        if (out_frames != nullptr) {
            *out_frames = 0u;
        }
        auto* self = static_cast<EspDacAudioOut*>(ctx);
        if (self == nullptr || !self->accepts(token)) {
            return LHAL_IF_V2_CLOSED;
        }
        if (out_frames == nullptr) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        return LHAL_IF_V2_UNSUPPORTED;
    }

    static const void* opQueryExt(void* /*ctx*/, uint64_t /*token*/, uint32_t /*ext_id*/) noexcept
    {
        return nullptr;
    }

    EspDacAudioOutConfig _cfg{};
    dac_continuous_handle_t _dac_handle = nullptr;
    bool _dac_enabled                   = false;
    uint8_t _stage[kStageBytes]{};
    lhal_if_v2_audio_format_t _active_format{};
    std::atomic<bool> _running{false};
    bool _pa_enabled          = false;
    bool _pending_pa_off      = false;
    bool _cross_task_deferred = false;
    void* _owner_task         = nullptr;
    uint64_t _token           = 0u;
};

}  // namespace lhal::v2::variants::frameworks::espidf::audio

#endif  // defined(LHAL_V2_HAS_ESP_DAC_AUDIO)

#endif  // LHAL_V2_VARIANTS_FRAMEWORKS_ESPIDF_HAL_AUDIO_ESP_DAC_AUDIO_HPP_
