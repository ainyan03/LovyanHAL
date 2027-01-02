// SPDX-License-Identifier: MIT
//
// Supported: ES8388 (hardware: M5Stack Tab5; host tests).
//
// Standalone Everest Semiconductor ES8388 stereo audio codec driver over
// `lhal_if::v2::I2cHandle` wrapping optional `AudioOutHandle` and/or
// `AudioInHandle` streams. Zero dependency on HAL internals or SDK headers.
// Note: ES8388 has no chip-ID register; begin() verifies I2C ACK via probe().
#ifndef LHAL_V2_DRIVERS_AUDIO_ES8388_HPP_
#define LHAL_V2_DRIVERS_AUDIO_ES8388_HPP_

#include "detail.hpp"

#include <atomic>
#include <cstdint>

namespace lhal::v2::drivers::audio {

struct Es8388Config {
    uint16_t i2c_addr            = 0x10u;  ///< Default 0x10 (alt 0x11).
    uint32_t freq_hz             = 400000u;
    uint32_t lock_wait_us        = 50000u;
    uint8_t i2c_retries          = 2u;
    int16_t default_dac_centi_db = 0;  ///< 0 dB (0x00), down to -9600 (-96 dB, 0xC0).
    int16_t default_adc_centi_db = 0;
    AudioDriverHooks hooks{};
};

/// Everest Semiconductor ES8388 stereo codec with click-free soft-ramp DAC
/// power-up/down and independent output/input gain and mute controls.
class Es8388 {
public:
    static constexpr uint16_t kDefaultAddr0    = 0x10u;
    static constexpr uint16_t kDefaultAddr1    = 0x11u;
    static constexpr uint8_t kRegChipCtrl1     = 0x00u;
    static constexpr uint8_t kRegChipCtrl2     = 0x01u;
    static constexpr uint8_t kRegChipPower     = 0x02u;
    static constexpr uint8_t kRegAdcPower      = 0x03u;
    static constexpr uint8_t kRegDacPower      = 0x04u;
    static constexpr uint8_t kRegAdcCtrl7      = 0x0Fu;
    static constexpr uint8_t kRegLAdcVol       = 0x10u;
    static constexpr uint8_t kRegRAdcVol       = 0x11u;
    static constexpr uint8_t kRegDacCtrl3      = 0x19u;
    static constexpr uint8_t kRegLDacVol       = 0x1Au;
    static constexpr uint8_t kRegRDacVol       = 0x1Bu;
    static constexpr uint8_t kDacCtrl3Base     = 0x20u;
    static constexpr uint8_t kMuteBit          = 0x04u;
    static constexpr int16_t kMinGainCentiDb   = -9600;
    static constexpr int16_t kMaxGainCentiDb   = 0;
    static constexpr uint16_t kGainStepCentiDb = 50u;
    static constexpr uint16_t kGainStepCount   = 193u;

    Es8388()                         = default;
    Es8388(const Es8388&)            = delete;
    Es8388& operator=(const Es8388&) = delete;
    ~Es8388()
    {
        end();
    }

    static constexpr int16_t clampGainCentiDb(int16_t centi_db) noexcept
    {
        if (centi_db < kMinGainCentiDb) return kMinGainCentiDb;
        if (centi_db > kMaxGainCentiDb) return kMaxGainCentiDb;
        return centi_db;
    }

    static constexpr uint8_t gainCentiDbToReg(int16_t centi_db) noexcept
    {
        const int16_t clamped = clampGainCentiDb(centi_db);
        const int32_t atten   = (static_cast<int32_t>(-clamped) + 25) / 50;
        if (atten <= 0) return 0x00u;
        if (atten >= 0xC0) return 0xC0u;
        return static_cast<uint8_t>(atten);
    }

    static constexpr int16_t regToGainCentiDb(uint8_t reg_val) noexcept
    {
        const int32_t capped = (reg_val > 0xC0u) ? 0xC0 : static_cast<int32_t>(reg_val);
        return static_cast<int16_t>(-capped * 50);
    }

    lhal_if_v2_status_t begin(lhal_if::v2::I2cHandle i2c, lhal_if::v2::AudioOutHandle inner_out,
                              lhal_if::v2::AudioInHandle inner_in, const Es8388Config& cfg = {}) noexcept
    {
        if (!i2c.valid() || cfg.i2c_addr > 0x7Fu || (!inner_out.valid() && !inner_in.valid())) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        end();
        detail::I2cRegHelper i2c_dev{};
        auto st = i2c_dev.begin(i2c, cfg.i2c_addr, cfg.freq_hz, cfg.lock_wait_us);
        if (st != LHAL_IF_V2_OK) return st;
        st = i2c_dev.probe();
        if (st != LHAL_IF_V2_OK) return st;

        _i2c          = i2c_dev;
        _inner_out    = inner_out;
        _inner_in     = inner_in;
        _cfg          = cfg;
        _dac_vol_reg  = gainCentiDbToReg(cfg.default_dac_centi_db);
        _adc_vol_reg  = gainCentiDbToReg(cfg.default_adc_centi_db);
        _dac_muted    = false;
        _adc_muted    = false;
        _out_running  = false;
        _in_running   = false;
        _out_powered  = true;
        _in_powered   = true;
        _out_sleeping = false;
        _in_sleeping  = false;
        _out_token    = inner_out.valid() ? detail::nextAudioDriverToken() : 0u;
        _in_token     = inner_in.valid() ? detail::nextAudioDriverToken() : 0u;
        return LHAL_IF_V2_OK;
    }

    void end() noexcept
    {
        const uint64_t had_out = _out_token;
        const uint64_t had_in  = _in_token;
        _out_token             = 0u;
        _in_token              = 0u;
        if (had_out == 0u && had_in == 0u) return;
        if (_out_running) {
            (void)detail::setPa(_cfg.hooks, false);
            (void)_i2c.writeReg8(kRegDacCtrl3, static_cast<uint8_t>(kDacCtrl3Base | kMuteBit));
            detail::delayMs(_cfg.hooks, 1u);
            (void)_i2c.writeReg8(kRegDacPower, 0xC0u);
            bool stopped = false;
            (void)_inner_out.stop(&stopped, LHAL_IF_V2_AUDIO_STOP_NONE);
            _out_running = false;
        }
        if (_in_running) {
            (void)_i2c.writeReg8(kRegAdcPower, 0xFFu);
            bool stopped = false;
            (void)_inner_in.stop(&stopped, LHAL_IF_V2_AUDIO_STOP_NONE);
            _in_running = false;
        }
        (void)_i2c.writeReg8(kRegChipPower, 0xFFu);
        _inner_out      = {};
        _inner_in       = {};
        _pending_pa_off = false;
    }

    lhal_if::v2::AudioOutHandle audioOutHandle() noexcept
    {
        static constexpr lhal_if_v2_audio_out_ops_t kOps{&Es8388::outGetInfo,        &Es8388::outStart,
                                                         &Es8388::outStop,           &Es8388::outWrite,
                                                         &Es8388::outWritableFrames, &Es8388::outQueryExt};
        return lhal_if_v2_audio_out_handle_t{this, &kOps, _out_token};
    }

    lhal_if::v2::AudioInHandle audioInHandle() noexcept
    {
        static constexpr lhal_if_v2_audio_in_ops_t kOps{&Es8388::inGetInfo,        &Es8388::inStart,
                                                        &Es8388::inStop,           &Es8388::inRead,
                                                        &Es8388::inReadableFrames, &Es8388::inQueryExt};
        return lhal_if_v2_audio_in_handle_t{this, &kOps, _in_token};
    }

private:
    bool acceptsOut(uint64_t token) const noexcept
    {
        return token != 0u && _out_token == token;
    }

    bool acceptsIn(uint64_t token) const noexcept
    {
        return token != 0u && _in_token == token;
    }

    lhal_if_v2_status_t initDacRegsLocked(bool keep_adc_powered) const noexcept
    {
        if (!keep_adc_powered) {
            const detail::I2cRegHelper::RegPair reset_seq[] = {
                {kRegChipCtrl1, 0x80u},
                {kRegChipCtrl1, 0x00u},
                {kRegChipCtrl1, 0x00u},
            };
            const auto rst_st =
                _i2c.writePairs(reset_seq, sizeof(reset_seq) / sizeof(reset_seq[0]), _cfg.hooks, _cfg.i2c_retries);
            if (rst_st != LHAL_IF_V2_OK) return rst_st;
        }
        const detail::I2cRegHelper::RegPair seq[] = {
            {kRegChipCtrl1, 0x0Eu},
            {kRegChipCtrl2, 0x00u},
            {kRegChipPower, keep_adc_powered ? uint8_t{0x00u} : uint8_t{0x0Au}},
            {kRegAdcPower, keep_adc_powered ? uint8_t{0x09u} : uint8_t{0xFFu}},
            {kRegDacPower, 0x3Cu},  // DAC L/R up, LOUT1/ROUT1/LOUT2/ROUT2 enabled
            {5u, 0x00u},
            {6u, 0x00u},
            {7u, 0x7Cu},   // VSEL
            {8u, 0x00u},   // I2S slave mode
            {23u, 0x18u},  // 16-bit I2S
            {24u, 0x00u},  // MCLK ratio 128/default
            {kRegDacCtrl3, static_cast<uint8_t>(kDacCtrl3Base | (_dac_muted ? kMuteBit : 0u))},
            {kRegLDacVol, _dac_vol_reg},
            {kRegRDacVol, _dac_vol_reg},
            {28u, 0x08u},  // Click-free power up/down
            {29u, 0x00u},
            {38u, 0x00u},
            {39u, 0xB8u},  // Left mixer
            {42u, 0xB8u},  // Right mixer
            {43u, 0x08u},  // Separate ADC/DAC
            {45u, 0x00u},
            {46u, 0x21u},
            {47u, 0x21u},
            {48u, 0x21u},
            {49u, 0x21u},
        };
        return _i2c.writePairs(seq, sizeof(seq) / sizeof(seq[0]), _cfg.hooks, _cfg.i2c_retries);
    }

    lhal_if_v2_status_t initAdcRegsLocked(bool keep_dac_powered) const noexcept
    {
        if (!keep_dac_powered) {
            const detail::I2cRegHelper::RegPair ana_seq[] = {
                {kRegChipCtrl1, 0x0Eu},
                {kRegChipCtrl2, 0x00u},
            };
            const auto ana_st =
                _i2c.writePairs(ana_seq, sizeof(ana_seq) / sizeof(ana_seq[0]), _cfg.hooks, _cfg.i2c_retries);
            if (ana_st != LHAL_IF_V2_OK) return ana_st;
        }
        const detail::I2cRegHelper::RegPair seq[] = {
            {kRegChipPower, keep_dac_powered ? uint8_t{0x00u} : uint8_t{0x05u}},
            {kRegAdcPower, 0x09u},
            {8u, 0x00u},
            {9u, 0x88u},
            {10u, 0x00u},
            {12u, 0x0Cu},
            {13u, 0x02u},
            {kRegAdcCtrl7, _adc_muted ? kMuteBit : uint8_t{0x00u}},
            {kRegLAdcVol, _adc_vol_reg},
            {kRegRAdcVol, _adc_vol_reg},
        };
        return _i2c.writePairs(seq, sizeof(seq) / sizeof(seq[0]), _cfg.hooks, _cfg.i2c_retries);
    }

    // --- Output ops ---
    static lhal_if_v2_status_t outGetInfo(void* ctx, uint64_t token, lhal_if_v2_audio_info_t* out_info) noexcept
    {
        auto* self = static_cast<Es8388*>(ctx);
        if (self == nullptr || !self->acceptsOut(token)) return LHAL_IF_V2_CLOSED;
        if (out_info == nullptr) return LHAL_IF_V2_INVALID_ARGUMENT;
        const auto st = self->_inner_out.getInfo(*out_info);
        if (st != LHAL_IF_V2_OK) return st;
        out_info->caps = (out_info->caps & ~detail::kAudioExtCapMask) | LHAL_IF_V2_AUDIO_CAP_EXT_GAIN |
                         LHAL_IF_V2_AUDIO_CAP_EXT_POWER;
        out_info->state = self->_out_running ? LHAL_IF_V2_AUDIO_STATE_RUNNING : LHAL_IF_V2_AUDIO_STATE_STOPPED;
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t outStart(void* ctx, uint64_t token, const lhal_if_v2_audio_format_t* format) noexcept
    {
        auto* self = static_cast<Es8388*>(ctx);
        if (self == nullptr || !self->acceptsOut(token)) return LHAL_IF_V2_CLOSED;
        if (!detail::isValidAudioFormat(format)) return LHAL_IF_V2_INVALID_ARGUMENT;
        detail::CallbackLockGuard lock{self->_cfg.hooks};
        if (!lock.locked()) return LHAL_IF_V2_BUSY;
        if (self->_out_running) return LHAL_IF_V2_INVALID_STATE;

        auto st = self->_inner_out.start(*format);
        if (st != LHAL_IF_V2_OK) return st;

        st = self->initDacRegsLocked(self->_in_running);
        if (st != LHAL_IF_V2_OK) {
            (void)self->_i2c.writeReg8(kRegDacPower, 0xC0u);
            if (!self->_in_running) (void)self->_i2c.writeReg8(kRegChipPower, 0xFFu);
            bool stopped = false;
            (void)self->_inner_out.stop(&stopped, LHAL_IF_V2_AUDIO_STOP_NONE);
            return st;
        }
        st = detail::setPa(self->_cfg.hooks, true);
        if (st != LHAL_IF_V2_OK) {
            (void)detail::setPa(self->_cfg.hooks, false);
            (void)self->_i2c.writeReg8(kRegDacCtrl3, static_cast<uint8_t>(kDacCtrl3Base | kMuteBit));
            detail::delayMs(self->_cfg.hooks, 1u);
            (void)self->_i2c.writeReg8(kRegDacPower, 0xC0u);
            if (!self->_in_running) (void)self->_i2c.writeReg8(kRegChipPower, 0xFFu);
            bool stopped = false;
            (void)self->_inner_out.stop(&stopped, LHAL_IF_V2_AUDIO_STOP_NONE);
            return st;
        }
        self->_out_powered  = true;
        self->_out_sleeping = false;
        self->_out_running  = true;
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t outStop(void* ctx, uint64_t token, uint32_t flags, uint8_t* out_stopped) noexcept
    {
        if (out_stopped != nullptr) *out_stopped = 0u;
        auto* self = static_cast<Es8388*>(ctx);
        if (self == nullptr || !self->acceptsOut(token)) return LHAL_IF_V2_CLOSED;
        if (flags != LHAL_IF_V2_AUDIO_STOP_NONE) return LHAL_IF_V2_INVALID_ARGUMENT;
        detail::CallbackLockGuard lock{self->_cfg.hooks};
        if (!lock.locked()) return LHAL_IF_V2_BUSY;
        if (!self->_out_running) return LHAL_IF_V2_INVALID_STATE;

        // Click-free shutdown while MCLK/BCLK are still running.
        lhal_if_v2_status_t err = detail::setPa(self->_cfg.hooks, false);
        if (err != LHAL_IF_V2_OK && !detail::isPermanentHookError(err)) {
            self->_pending_pa_off = true;
            return err;
        }
        const auto m_st = self->_i2c.writeReg8(kRegDacCtrl3, static_cast<uint8_t>(kDacCtrl3Base | kMuteBit));
        if (err == LHAL_IF_V2_OK) err = m_st;
        detail::delayMs(self->_cfg.hooks, 1u);
        bool inner_stopped = false;
        const auto stop_st = self->_inner_out.stop(&inner_stopped, flags);
        if (!inner_stopped && stop_st != LHAL_IF_V2_CLOSED) {
            (void)self->_i2c.writeReg8(kRegDacCtrl3,
                                       static_cast<uint8_t>(kDacCtrl3Base | (self->_dac_muted ? kMuteBit : 0u)));
            (void)detail::setPa(self->_cfg.hooks, true);
            self->_pending_pa_off = false;
            return stop_st != LHAL_IF_V2_OK ? stop_st : LHAL_IF_V2_INVALID_STATE;
        }
        if (err == LHAL_IF_V2_OK) err = stop_st;
        const auto p_st = self->_i2c.writeReg8(kRegDacPower, 0xC0u);
        if (err == LHAL_IF_V2_OK) err = p_st;
        if (!self->_in_running) {
            const auto c_st = self->_i2c.writeReg8(kRegChipPower, 0xFFu);
            if (err == LHAL_IF_V2_OK) err = c_st;
        }
        self->_pending_pa_off = false;
        self->_out_running    = false;
        if (out_stopped != nullptr) *out_stopped = 1u;
        return err;
    }

    static lhal_if_v2_status_t outWrite(void* ctx, uint64_t token, const void* frames, size_t frame_count,
                                        uint32_t timeout_us, size_t* out_frames) noexcept
    {
        if (out_frames != nullptr) *out_frames = 0u;
        auto* self = static_cast<Es8388*>(ctx);
        if (self == nullptr || !self->acceptsOut(token)) return LHAL_IF_V2_CLOSED;
        if (!self->_out_running || self->_pending_pa_off) return LHAL_IF_V2_INVALID_STATE;
        return self->_inner_out.write(frames, frame_count, timeout_us, out_frames);
    }

    static lhal_if_v2_status_t outWritableFrames(void* ctx, uint64_t token, size_t* out_frames) noexcept
    {
        if (out_frames != nullptr) *out_frames = 0u;
        auto* self = static_cast<Es8388*>(ctx);
        if (self == nullptr || !self->acceptsOut(token)) return LHAL_IF_V2_CLOSED;
        if (out_frames == nullptr) return LHAL_IF_V2_INVALID_ARGUMENT;
        return self->_inner_out.writableFrames(*out_frames);
    }

    static lhal_if_v2_status_t outGainGetRange(void* ctx, uint64_t token,
                                               lhal_if_v2_audio_gain_range_t* out_range) noexcept
    {
        auto* self = static_cast<Es8388*>(ctx);
        if (self == nullptr || !self->acceptsOut(token)) return LHAL_IF_V2_CLOSED;
        if (out_range == nullptr) return LHAL_IF_V2_INVALID_ARGUMENT;
        *out_range = {kMinGainCentiDb, kMaxGainCentiDb, kGainStepCentiDb, kGainStepCount};
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t outGainSet(void* ctx, uint64_t token, int16_t centi_db, int16_t* out_applied) noexcept
    {
        auto* self = static_cast<Es8388*>(ctx);
        if (self == nullptr || !self->acceptsOut(token)) return LHAL_IF_V2_CLOSED;
        detail::CallbackLockGuard lock{self->_cfg.hooks};
        if (!lock.locked()) return LHAL_IF_V2_BUSY;
        const uint8_t reg_val = gainCentiDbToReg(centi_db);
        auto st               = self->_i2c.writeReg8(kRegLDacVol, reg_val);
        if (st == LHAL_IF_V2_OK) st = self->_i2c.writeReg8(kRegRDacVol, reg_val);
        if (st != LHAL_IF_V2_OK) return st;
        self->_dac_vol_reg = reg_val;
        if (out_applied != nullptr) *out_applied = regToGainCentiDb(reg_val);
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t outGainGet(void* ctx, uint64_t token, int16_t* out_centi_db) noexcept
    {
        auto* self = static_cast<Es8388*>(ctx);
        if (self == nullptr || !self->acceptsOut(token)) return LHAL_IF_V2_CLOSED;
        if (out_centi_db == nullptr) return LHAL_IF_V2_INVALID_ARGUMENT;
        *out_centi_db = regToGainCentiDb(self->_dac_vol_reg);
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t outMuteSet(void* ctx, uint64_t token, uint8_t muted) noexcept
    {
        auto* self = static_cast<Es8388*>(ctx);
        if (self == nullptr || !self->acceptsOut(token)) return LHAL_IF_V2_CLOSED;
        detail::CallbackLockGuard lock{self->_cfg.hooks};
        if (!lock.locked()) return LHAL_IF_V2_BUSY;
        const uint8_t val = static_cast<uint8_t>(kDacCtrl3Base | (muted != 0u ? kMuteBit : 0u));
        const auto st     = self->_i2c.writeReg8(kRegDacCtrl3, val);
        if (st != LHAL_IF_V2_OK) return st;
        self->_dac_muted = (muted != 0u);
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t outMuteGet(void* ctx, uint64_t token, uint8_t* out_muted) noexcept
    {
        auto* self = static_cast<Es8388*>(ctx);
        if (self == nullptr || !self->acceptsOut(token)) return LHAL_IF_V2_CLOSED;
        if (out_muted == nullptr) return LHAL_IF_V2_INVALID_ARGUMENT;
        *out_muted = self->_dac_muted ? 1u : 0u;
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t outPowerSet(void* ctx, uint64_t token, uint8_t on) noexcept
    {
        auto* self = static_cast<Es8388*>(ctx);
        if (self == nullptr || !self->acceptsOut(token)) return LHAL_IF_V2_CLOSED;
        detail::CallbackLockGuard lock{self->_cfg.hooks};
        if (!lock.locked()) return LHAL_IF_V2_BUSY;
        if (on == 0u && (self->_out_running || self->_in_running)) return LHAL_IF_V2_INVALID_STATE;
        const auto st = self->_i2c.writeReg8(kRegDacPower, on != 0u ? 0x3Cu : 0xC0u);
        if (st == LHAL_IF_V2_OK) self->_out_powered = (on != 0u);
        return st;
    }

    static lhal_if_v2_status_t outSleepSet(void* ctx, uint64_t token, uint8_t sleep) noexcept
    {
        auto* self = static_cast<Es8388*>(ctx);
        if (self == nullptr || !self->acceptsOut(token)) return LHAL_IF_V2_CLOSED;
        detail::CallbackLockGuard lock{self->_cfg.hooks};
        if (!lock.locked()) return LHAL_IF_V2_BUSY;
        if (sleep != 0u && self->_out_running) return LHAL_IF_V2_INVALID_STATE;
        const auto st = self->_i2c.writeReg8(kRegDacPower, sleep != 0u ? 0xC0u : 0x3Cu);
        if (st == LHAL_IF_V2_OK) self->_out_sleeping = (sleep != 0u);
        return st;
    }

    static const void* outQueryExt(void* ctx, uint64_t token, uint32_t ext_id) noexcept
    {
        auto* self = static_cast<Es8388*>(ctx);
        if (self == nullptr || !self->acceptsOut(token)) return nullptr;
        static constexpr lhal_if_v2_audio_ext_gain_t kGain{&Es8388::outGainGetRange, &Es8388::outGainSet,
                                                           &Es8388::outGainGet, &Es8388::outMuteSet,
                                                           &Es8388::outMuteGet};
        static constexpr lhal_if_v2_audio_ext_power_t kPower{&Es8388::outPowerSet, &Es8388::outSleepSet};
        if (ext_id == LHAL_IF_V2_AUDIO_EXT_GAIN) return &kGain;
        if (ext_id == LHAL_IF_V2_AUDIO_EXT_POWER) return &kPower;
        return nullptr;
    }

    // --- Input ops ---
    static lhal_if_v2_status_t inGetInfo(void* ctx, uint64_t token, lhal_if_v2_audio_info_t* out_info) noexcept
    {
        auto* self = static_cast<Es8388*>(ctx);
        if (self == nullptr || !self->acceptsIn(token)) return LHAL_IF_V2_CLOSED;
        if (out_info == nullptr) return LHAL_IF_V2_INVALID_ARGUMENT;
        const auto st = self->_inner_in.getInfo(*out_info);
        if (st != LHAL_IF_V2_OK) return st;
        out_info->caps = (out_info->caps & ~detail::kAudioExtCapMask) | LHAL_IF_V2_AUDIO_CAP_EXT_GAIN |
                         LHAL_IF_V2_AUDIO_CAP_EXT_POWER;
        out_info->state = self->_in_running ? LHAL_IF_V2_AUDIO_STATE_RUNNING : LHAL_IF_V2_AUDIO_STATE_STOPPED;
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t inStart(void* ctx, uint64_t token, const lhal_if_v2_audio_format_t* format) noexcept
    {
        auto* self = static_cast<Es8388*>(ctx);
        if (self == nullptr || !self->acceptsIn(token)) return LHAL_IF_V2_CLOSED;
        if (!detail::isValidAudioFormat(format)) return LHAL_IF_V2_INVALID_ARGUMENT;
        detail::CallbackLockGuard lock{self->_cfg.hooks};
        if (!lock.locked()) return LHAL_IF_V2_BUSY;
        if (self->_in_running) return LHAL_IF_V2_INVALID_STATE;
        auto st = self->_inner_in.start(*format);
        if (st != LHAL_IF_V2_OK) return st;
        st = self->initAdcRegsLocked(self->_out_running);
        if (st != LHAL_IF_V2_OK) {
            (void)self->_i2c.writeReg8(kRegAdcPower, 0xFFu);
            if (!self->_out_running) (void)self->_i2c.writeReg8(kRegChipPower, 0xFFu);
            bool stopped = false;
            (void)self->_inner_in.stop(&stopped, LHAL_IF_V2_AUDIO_STOP_NONE);
            return st;
        }
        self->_in_powered  = true;
        self->_in_sleeping = false;
        self->_in_running  = true;
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t inStop(void* ctx, uint64_t token, uint32_t flags, uint8_t* out_stopped) noexcept
    {
        if (out_stopped != nullptr) *out_stopped = 0u;
        auto* self = static_cast<Es8388*>(ctx);
        if (self == nullptr || !self->acceptsIn(token)) return LHAL_IF_V2_CLOSED;
        if (flags != LHAL_IF_V2_AUDIO_STOP_NONE) return LHAL_IF_V2_INVALID_ARGUMENT;
        detail::CallbackLockGuard lock{self->_cfg.hooks};
        if (!lock.locked()) return LHAL_IF_V2_BUSY;
        if (!self->_in_running) return LHAL_IF_V2_INVALID_STATE;

        bool inner_stopped      = false;
        lhal_if_v2_status_t err = self->_inner_in.stop(&inner_stopped, flags);
        if (!inner_stopped && err != LHAL_IF_V2_CLOSED) {
            return err != LHAL_IF_V2_OK ? err : LHAL_IF_V2_INVALID_STATE;
        }
        const auto a_st = self->_i2c.writeReg8(kRegAdcPower, 0xFFu);
        if (err == LHAL_IF_V2_OK) err = a_st;
        if (!self->_out_running) {
            const auto c_st = self->_i2c.writeReg8(kRegChipPower, 0xFFu);
            if (err == LHAL_IF_V2_OK) err = c_st;
        }
        self->_in_running = false;
        if (out_stopped != nullptr) *out_stopped = 1u;
        return err;
    }

    static lhal_if_v2_status_t inRead(void* ctx, uint64_t token, void* frames, size_t frame_count, uint32_t timeout_us,
                                      size_t* out_frames) noexcept
    {
        if (out_frames != nullptr) *out_frames = 0u;
        auto* self = static_cast<Es8388*>(ctx);
        if (self == nullptr || !self->acceptsIn(token)) return LHAL_IF_V2_CLOSED;
        if (!self->_in_running) return LHAL_IF_V2_INVALID_STATE;
        return self->_inner_in.read(frames, frame_count, timeout_us, out_frames);
    }

    static lhal_if_v2_status_t inReadableFrames(void* ctx, uint64_t token, size_t* out_frames) noexcept
    {
        if (out_frames != nullptr) *out_frames = 0u;
        auto* self = static_cast<Es8388*>(ctx);
        if (self == nullptr || !self->acceptsIn(token)) return LHAL_IF_V2_CLOSED;
        if (out_frames == nullptr) return LHAL_IF_V2_INVALID_ARGUMENT;
        return self->_inner_in.readableFrames(*out_frames);
    }

    static lhal_if_v2_status_t inGainGetRange(void* ctx, uint64_t token,
                                              lhal_if_v2_audio_gain_range_t* out_range) noexcept
    {
        auto* self = static_cast<Es8388*>(ctx);
        if (self == nullptr || !self->acceptsIn(token)) return LHAL_IF_V2_CLOSED;
        if (out_range == nullptr) return LHAL_IF_V2_INVALID_ARGUMENT;
        *out_range = {kMinGainCentiDb, kMaxGainCentiDb, kGainStepCentiDb, kGainStepCount};
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t inGainSet(void* ctx, uint64_t token, int16_t centi_db, int16_t* out_applied) noexcept
    {
        auto* self = static_cast<Es8388*>(ctx);
        if (self == nullptr || !self->acceptsIn(token)) return LHAL_IF_V2_CLOSED;
        detail::CallbackLockGuard lock{self->_cfg.hooks};
        if (!lock.locked()) return LHAL_IF_V2_BUSY;
        const uint8_t reg_val = gainCentiDbToReg(centi_db);
        auto st               = self->_i2c.writeReg8(kRegLAdcVol, reg_val);
        if (st == LHAL_IF_V2_OK) st = self->_i2c.writeReg8(kRegRAdcVol, reg_val);
        if (st != LHAL_IF_V2_OK) return st;
        self->_adc_vol_reg = reg_val;
        if (out_applied != nullptr) *out_applied = regToGainCentiDb(reg_val);
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t inGainGet(void* ctx, uint64_t token, int16_t* out_centi_db) noexcept
    {
        auto* self = static_cast<Es8388*>(ctx);
        if (self == nullptr || !self->acceptsIn(token)) return LHAL_IF_V2_CLOSED;
        if (out_centi_db == nullptr) return LHAL_IF_V2_INVALID_ARGUMENT;
        *out_centi_db = regToGainCentiDb(self->_adc_vol_reg);
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t inMuteSet(void* ctx, uint64_t token, uint8_t muted) noexcept
    {
        auto* self = static_cast<Es8388*>(ctx);
        if (self == nullptr || !self->acceptsIn(token)) return LHAL_IF_V2_CLOSED;
        detail::CallbackLockGuard lock{self->_cfg.hooks};
        if (!lock.locked()) return LHAL_IF_V2_BUSY;
        const auto st = self->_i2c.writeReg8(kRegAdcCtrl7, muted != 0u ? kMuteBit : uint8_t{0x00u});
        if (st != LHAL_IF_V2_OK) return st;
        self->_adc_muted = (muted != 0u);
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t inMuteGet(void* ctx, uint64_t token, uint8_t* out_muted) noexcept
    {
        auto* self = static_cast<Es8388*>(ctx);
        if (self == nullptr || !self->acceptsIn(token)) return LHAL_IF_V2_CLOSED;
        if (out_muted == nullptr) return LHAL_IF_V2_INVALID_ARGUMENT;
        *out_muted = self->_adc_muted ? 1u : 0u;
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t inPowerSet(void* ctx, uint64_t token, uint8_t on) noexcept
    {
        auto* self = static_cast<Es8388*>(ctx);
        if (self == nullptr || !self->acceptsIn(token)) return LHAL_IF_V2_CLOSED;
        detail::CallbackLockGuard lock{self->_cfg.hooks};
        if (!lock.locked()) return LHAL_IF_V2_BUSY;
        if (on == 0u && (self->_out_running || self->_in_running)) return LHAL_IF_V2_INVALID_STATE;
        const auto st = self->_i2c.writeReg8(kRegAdcPower, on != 0u ? 0x09u : 0xFFu);
        if (st == LHAL_IF_V2_OK) self->_in_powered = (on != 0u);
        return st;
    }

    static lhal_if_v2_status_t inSleepSet(void* ctx, uint64_t token, uint8_t sleep) noexcept
    {
        auto* self = static_cast<Es8388*>(ctx);
        if (self == nullptr || !self->acceptsIn(token)) return LHAL_IF_V2_CLOSED;
        detail::CallbackLockGuard lock{self->_cfg.hooks};
        if (!lock.locked()) return LHAL_IF_V2_BUSY;
        if (sleep != 0u && self->_in_running) return LHAL_IF_V2_INVALID_STATE;
        const auto st = self->_i2c.writeReg8(kRegAdcPower, sleep != 0u ? 0xFFu : 0x09u);
        if (st == LHAL_IF_V2_OK) self->_in_sleeping = (sleep != 0u);
        return st;
    }

    static const void* inQueryExt(void* ctx, uint64_t token, uint32_t ext_id) noexcept
    {
        auto* self = static_cast<Es8388*>(ctx);
        if (self == nullptr || !self->acceptsIn(token)) return nullptr;
        static constexpr lhal_if_v2_audio_ext_gain_t kGain{&Es8388::inGainGetRange, &Es8388::inGainSet,
                                                           &Es8388::inGainGet, &Es8388::inMuteSet, &Es8388::inMuteGet};
        static constexpr lhal_if_v2_audio_ext_power_t kPower{&Es8388::inPowerSet, &Es8388::inSleepSet};
        if (ext_id == LHAL_IF_V2_AUDIO_EXT_GAIN) return &kGain;
        if (ext_id == LHAL_IF_V2_AUDIO_EXT_POWER) return &kPower;
        return nullptr;
    }

    detail::I2cRegHelper _i2c{};
    lhal_if::v2::AudioOutHandle _inner_out{};
    lhal_if::v2::AudioInHandle _inner_in{};
    Es8388Config _cfg{};
    uint8_t _dac_vol_reg = 0x00u;
    uint8_t _adc_vol_reg = 0x00u;
    bool _dac_muted      = false;
    bool _adc_muted      = false;
    bool _out_powered    = false;
    bool _in_powered     = false;
    bool _out_sleeping   = false;
    bool _in_sleeping    = false;
    bool _pending_pa_off = false;
    std::atomic<bool> _out_running{false};
    std::atomic<bool> _in_running{false};
    uint64_t _out_token = 0u;
    uint64_t _in_token  = 0u;
};

}  // namespace lhal::v2::drivers::audio

#endif  // LHAL_V2_DRIVERS_AUDIO_ES8388_HPP_
