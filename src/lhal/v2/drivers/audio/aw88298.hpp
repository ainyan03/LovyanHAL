// SPDX-License-Identifier: MIT
//
// Supported: AW88298 (hardware: M5Stack CoreS3; host tests).
//
// Standalone Awinic AW88298 digital Smart-K Class-D audio amplifier driver over
// `lhal_if::v2::I2cHandle` (16-bit big-endian registers) wrapping an
// `AudioOutHandle`. Zero dependency on HAL internals or SDK headers.
#ifndef LHAL_V2_DRIVERS_AUDIO_AW88298_HPP_
#define LHAL_V2_DRIVERS_AUDIO_AW88298_HPP_

#include "detail.hpp"

#include <atomic>
#include <cstdint>

namespace lhal::v2::drivers::audio {

struct Aw88298Config {
    uint16_t i2c_addr             = 0x36u;
    uint32_t freq_hz              = 400000u;
    uint32_t lock_wait_us         = 50000u;
    int16_t default_gain_centi_db = 0;        ///< 0 = full volume (0 dB), down to -9550 (-95.5 dB).
    uint16_t boost_reg61          = 0x0673u;  ///< Default disables internal smart boost.
    uint8_t hagc_holdth           = 0x64u;    ///< Low byte of HAGCCFG4 (0x0C).
    AudioDriverHooks hooks{};
};

/// Awinic AW88298 Smart-K I2S amplifier with hardware volume and HMUTE.
class Aw88298 {
public:
    static constexpr uint16_t kDefaultAddr     = 0x36u;
    static constexpr uint16_t kChipId          = 0x1852u;
    static constexpr uint8_t kRegId            = 0x00u;
    static constexpr uint8_t kRegSysCtrl       = 0x04u;
    static constexpr uint8_t kRegSysCtrl2      = 0x05u;
    static constexpr uint8_t kRegI2sCtrl       = 0x06u;
    static constexpr uint8_t kRegHagcCfg4      = 0x0Cu;
    static constexpr uint8_t kRegBoostCtrl     = 0x61u;
    static constexpr uint16_t kSysPwdnBit      = (1u << 0);
    static constexpr uint16_t kSysAmppdBit     = (1u << 1);
    static constexpr uint16_t kSysI2sEnBit     = (1u << 6);
    static constexpr uint16_t kSys2HmuteBit    = (1u << 4);
    static constexpr uint16_t kSysRunBase      = 0x4000u;
    static constexpr uint16_t kSys2Base        = 0x0008u;
    static constexpr uint16_t kI2sBck16x2Base  = 0x14C0u;
    static constexpr int16_t kMinGainCentiDb   = -9550;
    static constexpr int16_t kMaxGainCentiDb   = 0;
    static constexpr uint16_t kGainStepCentiDb = 50u;
    static constexpr uint16_t kGainStepCount   = 192u;

    Aw88298()                          = default;
    Aw88298(const Aw88298&)            = delete;
    Aw88298& operator=(const Aw88298&) = delete;
    ~Aw88298()
    {
        end();
    }

    static constexpr int16_t clampGainCentiDb(int16_t centi_db) noexcept
    {
        if (centi_db < kMinGainCentiDb) return kMinGainCentiDb;
        if (centi_db > kMaxGainCentiDb) return kMaxGainCentiDb;
        return centi_db;
    }

    /// Encodes centi-dB attenuation into the AW88298 HAGCCFG4 high byte:
    /// bits [7:4] = -6 dB/step (12 half-dB steps), bits [3:0] = -0.5 dB/step.
    static constexpr uint8_t gainCentiDbToVolByte(int16_t centi_db) noexcept
    {
        const int16_t clamped = clampGainCentiDb(centi_db);
        const int32_t atten   = (static_cast<int32_t>(-clamped) + 25) / 50;
        const int32_t coarse  = atten / 12;
        const int32_t fine    = atten % 12;
        return static_cast<uint8_t>((coarse << 4) | fine);
    }

    static constexpr int16_t volByteToGainCentiDb(uint8_t vol_byte) noexcept
    {
        const int32_t coarse = (vol_byte >> 4) & 0x0Fu;
        const int32_t fine   = vol_byte & 0x0Fu;
        const int32_t atten  = coarse * 12 + fine;
        const int32_t db     = -atten * 50;
        return (db < kMinGainCentiDb) ? kMinGainCentiDb : static_cast<int16_t>(db);
    }

    static constexpr uint8_t kRateTbl[] = {4u, 5u, 6u, 8u, 10u, 11u, 15u, 20u, 22u, 44u};

    static constexpr bool sampleRateToRegIdx(uint32_t rate_hz, uint16_t* out_idx) noexcept
    {
        if (rate_hz < 8000u || rate_hz > 96000u) {
            return false;
        }
        const uint32_t scaled = (rate_hz + 1102u) / 2205u;
        uint16_t idx          = 0u;
        while (idx < (sizeof(kRateTbl) / sizeof(kRateTbl[0])) && scaled > kRateTbl[idx]) {
            ++idx;
        }
        if (out_idx != nullptr) {
            *out_idx = idx;
        }
        return true;
    }

    lhal_if_v2_status_t begin(lhal_if::v2::I2cHandle i2c, lhal_if::v2::AudioOutHandle inner_out,
                              const Aw88298Config& cfg = {}) noexcept
    {
        if (!i2c.valid() || !inner_out.valid() || cfg.i2c_addr > 0x7Fu) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        end();
        detail::I2cRegHelper i2c_dev{};
        auto st = i2c_dev.begin(i2c, cfg.i2c_addr, cfg.freq_hz, cfg.lock_wait_us);
        if (st != LHAL_IF_V2_OK) {
            return st;
        }
        uint16_t chip_id = 0u;
        st               = i2c_dev.readReg16Be(kRegId, &chip_id);
        if (st != LHAL_IF_V2_OK) {
            return st;
        }
        if (chip_id != kChipId) {
            return LHAL_IF_V2_DEVICE_MISMATCH;
        }
        _i2c      = i2c_dev;
        _inner    = inner_out;
        _cfg      = cfg;
        _vol_byte = gainCentiDbToVolByte(cfg.default_gain_centi_db);
        _muted    = false;
        _powered  = true;
        _sleeping = false;
        _pa_on    = true;
        _running.store(false, std::memory_order_release);
        _pending_pa_off = false;
        _token          = detail::nextAudioDriverToken();
        return LHAL_IF_V2_OK;
    }

    void end() noexcept
    {
        const uint64_t had = _token;
        _token             = 0u;
        if (had == 0u) {
            return;
        }
        if (_running.load(std::memory_order_acquire)) {
            (void)_i2c.writeReg16Be(kRegSysCtrl, kSysRunBase);
            (void)detail::setPa(_cfg.hooks, false);
            bool stopped = false;
            (void)_inner.stop(&stopped, LHAL_IF_V2_AUDIO_STOP_NONE);
            _running.store(false, std::memory_order_release);
            _pending_pa_off = false;
        }
        _inner = {};
    }

    lhal_if_v2_status_t readChipId(uint16_t* out_id) const noexcept
    {
        if (!_i2c.isBound()) return LHAL_IF_V2_CLOSED;
        return _i2c.readReg16Be(kRegId, out_id);
    }

    lhal_if::v2::AudioOutHandle handle() noexcept
    {
        static constexpr lhal_if_v2_audio_out_ops_t kOps{&Aw88298::opGetInfo,        &Aw88298::opStart,
                                                         &Aw88298::opStop,           &Aw88298::opWrite,
                                                         &Aw88298::opWritableFrames, &Aw88298::opQueryExt};
        return lhal_if_v2_audio_out_handle_t{this, &kOps, _token};
    }

private:
    bool accepts(uint64_t token) const noexcept
    {
        return token != 0u && _token == token;
    }

    uint16_t hagcCfg4Value() const noexcept
    {
        return static_cast<uint16_t>((static_cast<uint16_t>(_vol_byte) << 8) | _cfg.hagc_holdth);
    }

    uint16_t sysCtrl2Value() const noexcept
    {
        return static_cast<uint16_t>(kSys2Base | (_muted ? kSys2HmuteBit : 0u));
    }

    static lhal_if_v2_status_t opGetInfo(void* ctx, uint64_t token, lhal_if_v2_audio_info_t* out_info) noexcept
    {
        auto* self = static_cast<Aw88298*>(ctx);
        if (self == nullptr || !self->accepts(token)) return LHAL_IF_V2_CLOSED;
        if (out_info == nullptr) return LHAL_IF_V2_INVALID_ARGUMENT;
        const auto st = self->_inner.getInfo(*out_info);
        if (st != LHAL_IF_V2_OK) return st;
        out_info->caps = (out_info->caps & ~detail::kAudioExtCapMask) | LHAL_IF_V2_AUDIO_CAP_EXT_GAIN |
                         LHAL_IF_V2_AUDIO_CAP_EXT_POWER;
        out_info->state = self->_running.load(std::memory_order_acquire) ? LHAL_IF_V2_AUDIO_STATE_RUNNING
                                                                         : LHAL_IF_V2_AUDIO_STATE_STOPPED;
        return LHAL_IF_V2_OK;
    }

    lhal_if_v2_status_t writeRunningRegsLocked(uint16_t rate_idx) const noexcept
    {
        const uint16_t i2s_ctrl = static_cast<uint16_t>(kI2sBck16x2Base | rate_idx);
        auto st                 = _i2c.writeReg16Be(kRegBoostCtrl, _cfg.boost_reg61);
        if (st == LHAL_IF_V2_OK) st = _i2c.writeReg16Be(kRegSysCtrl, kSysRunBase | kSysI2sEnBit);
        if (st == LHAL_IF_V2_OK) st = _i2c.writeReg16Be(kRegSysCtrl2, sysCtrl2Value());
        if (st == LHAL_IF_V2_OK) st = _i2c.writeReg16Be(kRegI2sCtrl, i2s_ctrl);
        if (st == LHAL_IF_V2_OK) st = _i2c.writeReg16Be(kRegHagcCfg4, hagcCfg4Value());
        return st;
    }

    static lhal_if_v2_status_t opStart(void* ctx, uint64_t token, const lhal_if_v2_audio_format_t* format) noexcept
    {
        auto* self = static_cast<Aw88298*>(ctx);
        if (self == nullptr || !self->accepts(token)) return LHAL_IF_V2_CLOSED;
        if (!detail::isValidAudioFormat(format)) return LHAL_IF_V2_INVALID_ARGUMENT;
        uint16_t rate_idx = 0u;
        if (!sampleRateToRegIdx(format->sample_rate_hz, &rate_idx)) {
            return LHAL_IF_V2_UNSUPPORTED;
        }
        if (self->_running.load(std::memory_order_acquire)) return LHAL_IF_V2_INVALID_STATE;

        auto st = self->_inner.start(*format);
        if (st != LHAL_IF_V2_OK) return st;

        st = detail::setPa(self->_cfg.hooks, true);
        if (st != LHAL_IF_V2_OK) {
            (void)detail::setPa(self->_cfg.hooks, false);
            self->_pa_on = false;
            bool stopped = false;
            (void)self->_inner.stop(&stopped, LHAL_IF_V2_AUDIO_STOP_NONE);
            return st;
        }
        self->_pa_on = true;

        st = self->writeRunningRegsLocked(rate_idx);
        if (st != LHAL_IF_V2_OK) {
            (void)self->_i2c.writeReg16Be(kRegSysCtrl, kSysRunBase);
            (void)detail::setPa(self->_cfg.hooks, false);
            self->_pa_on = false;
            bool stopped = false;
            (void)self->_inner.stop(&stopped, LHAL_IF_V2_AUDIO_STOP_NONE);
            return st;
        }
        self->_active_rate_idx = rate_idx;
        self->_pending_pa_off  = false;
        self->_powered         = true;
        self->_sleeping        = false;
        self->_running.store(true, std::memory_order_release);
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t opStop(void* ctx, uint64_t token, uint32_t flags, uint8_t* out_stopped) noexcept
    {
        if (out_stopped != nullptr) *out_stopped = 0u;
        auto* self = static_cast<Aw88298*>(ctx);
        if (self == nullptr || !self->accepts(token)) return LHAL_IF_V2_CLOSED;
        if (flags != LHAL_IF_V2_AUDIO_STOP_NONE) return LHAL_IF_V2_INVALID_ARGUMENT;
        if (!self->_running.load(std::memory_order_acquire)) return LHAL_IF_V2_INVALID_STATE;

        lhal_if_v2_status_t err = LHAL_IF_V2_OK;
        if (self->_pa_on || self->_cfg.hooks.set_pa == nullptr) {
            err = self->_i2c.writeReg16Be(kRegSysCtrl, kSysRunBase);
        }
        const auto pa_st = detail::setPa(self->_cfg.hooks, false);
        if (pa_st != LHAL_IF_V2_OK && !detail::isPermanentHookError(pa_st)) {
            self->_pending_pa_off = true;
            return pa_st;
        }
        if (pa_st == LHAL_IF_V2_OK) self->_pa_on = false;
        if (err == LHAL_IF_V2_OK) err = pa_st;
        bool inner_stopped = false;
        const auto stop_st = self->_inner.stop(&inner_stopped, flags);
        if (!inner_stopped && stop_st != LHAL_IF_V2_CLOSED) {
            if (detail::setPa(self->_cfg.hooks, true) == LHAL_IF_V2_OK) {
                self->_pa_on = true;
                (void)self->writeRunningRegsLocked(self->_active_rate_idx);
            }
            self->_pending_pa_off = false;
            return stop_st != LHAL_IF_V2_OK ? stop_st : LHAL_IF_V2_INVALID_STATE;
        }
        if (err == LHAL_IF_V2_OK) err = stop_st;
        self->_pending_pa_off = false;
        self->_running.store(false, std::memory_order_release);
        if (out_stopped != nullptr) *out_stopped = 1u;
        return err;
    }

    static lhal_if_v2_status_t opWrite(void* ctx, uint64_t token, const void* frames, size_t frame_count,
                                       uint32_t timeout_us, size_t* out_frames) noexcept
    {
        if (out_frames != nullptr) *out_frames = 0u;
        auto* self = static_cast<Aw88298*>(ctx);
        if (self == nullptr || !self->accepts(token)) return LHAL_IF_V2_CLOSED;
        if (!self->_running.load(std::memory_order_acquire) || self->_pending_pa_off) return LHAL_IF_V2_INVALID_STATE;
        return self->_inner.write(frames, frame_count, timeout_us, out_frames);
    }

    static lhal_if_v2_status_t opWritableFrames(void* ctx, uint64_t token, size_t* out_frames) noexcept
    {
        if (out_frames != nullptr) *out_frames = 0u;
        auto* self = static_cast<Aw88298*>(ctx);
        if (self == nullptr || !self->accepts(token)) return LHAL_IF_V2_CLOSED;
        if (out_frames == nullptr) return LHAL_IF_V2_INVALID_ARGUMENT;
        return self->_inner.writableFrames(*out_frames);
    }

    static lhal_if_v2_status_t gainGetRange(void* ctx, uint64_t token,
                                            lhal_if_v2_audio_gain_range_t* out_range) noexcept
    {
        auto* self = static_cast<Aw88298*>(ctx);
        if (self == nullptr || !self->accepts(token)) return LHAL_IF_V2_CLOSED;
        if (out_range == nullptr) return LHAL_IF_V2_INVALID_ARGUMENT;
        *out_range = {kMinGainCentiDb, kMaxGainCentiDb, kGainStepCentiDb, kGainStepCount};
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t gainSet(void* ctx, uint64_t token, int16_t centi_db, int16_t* out_applied) noexcept
    {
        auto* self = static_cast<Aw88298*>(ctx);
        if (self == nullptr || !self->accepts(token)) return LHAL_IF_V2_CLOSED;
        const uint8_t next_vol = gainCentiDbToVolByte(centi_db);
        if (self->_pa_on || self->_cfg.hooks.set_pa == nullptr) {
            const uint16_t reg_val =
                static_cast<uint16_t>((static_cast<uint16_t>(next_vol) << 8) | self->_cfg.hagc_holdth);
            const auto st = self->_i2c.writeReg16Be(kRegHagcCfg4, reg_val);
            if (st != LHAL_IF_V2_OK) return st;
        }
        self->_vol_byte = next_vol;
        if (out_applied != nullptr) {
            *out_applied = volByteToGainCentiDb(next_vol);
        }
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t gainGet(void* ctx, uint64_t token, int16_t* out_centi_db) noexcept
    {
        auto* self = static_cast<Aw88298*>(ctx);
        if (self == nullptr || !self->accepts(token)) return LHAL_IF_V2_CLOSED;
        if (out_centi_db == nullptr) return LHAL_IF_V2_INVALID_ARGUMENT;
        *out_centi_db = volByteToGainCentiDb(self->_vol_byte);
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t muteSet(void* ctx, uint64_t token, uint8_t muted) noexcept
    {
        auto* self = static_cast<Aw88298*>(ctx);
        if (self == nullptr || !self->accepts(token)) return LHAL_IF_V2_CLOSED;
        if (self->_pa_on || self->_cfg.hooks.set_pa == nullptr) {
            const uint16_t val = static_cast<uint16_t>(kSys2Base | (muted != 0u ? kSys2HmuteBit : 0u));
            const auto st      = self->_i2c.writeReg16Be(kRegSysCtrl2, val);
            if (st != LHAL_IF_V2_OK) return st;
        }
        self->_muted = (muted != 0u);
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t muteGet(void* ctx, uint64_t token, uint8_t* out_muted) noexcept
    {
        auto* self = static_cast<Aw88298*>(ctx);
        if (self == nullptr || !self->accepts(token)) return LHAL_IF_V2_CLOSED;
        if (out_muted == nullptr) return LHAL_IF_V2_INVALID_ARGUMENT;
        *out_muted = self->_muted ? 1u : 0u;
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t powerSet(void* ctx, uint64_t token, uint8_t on) noexcept
    {
        auto* self = static_cast<Aw88298*>(ctx);
        if (self == nullptr || !self->accepts(token)) return LHAL_IF_V2_CLOSED;
        if (self->_running.load(std::memory_order_acquire)) {
            return (on == 0u) ? LHAL_IF_V2_INVALID_STATE : LHAL_IF_V2_OK;
        }
        if (self->_pa_on || self->_cfg.hooks.set_pa == nullptr) {
            const uint16_t val =
                on != 0u ? kSysRunBase : static_cast<uint16_t>(kSysRunBase | kSysAmppdBit | kSysPwdnBit);
            const auto st = self->_i2c.writeReg16Be(kRegSysCtrl, val);
            if (st != LHAL_IF_V2_OK) return st;
        }
        self->_powered = (on != 0u);
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t sleepSet(void* ctx, uint64_t token, uint8_t sleep) noexcept
    {
        auto* self = static_cast<Aw88298*>(ctx);
        if (self == nullptr || !self->accepts(token)) return LHAL_IF_V2_CLOSED;
        if (self->_running.load(std::memory_order_acquire)) {
            return (sleep != 0u) ? LHAL_IF_V2_INVALID_STATE : LHAL_IF_V2_OK;
        }
        if (self->_pa_on || self->_cfg.hooks.set_pa == nullptr) {
            const uint16_t val = sleep != 0u ? static_cast<uint16_t>(kSysRunBase | kSysAmppdBit) : kSysRunBase;
            const auto st      = self->_i2c.writeReg16Be(kRegSysCtrl, val);
            if (st != LHAL_IF_V2_OK) return st;
        }
        self->_sleeping = (sleep != 0u);
        return LHAL_IF_V2_OK;
    }

    static const void* opQueryExt(void* ctx, uint64_t token, uint32_t ext_id) noexcept
    {
        auto* self = static_cast<Aw88298*>(ctx);
        if (self == nullptr || !self->accepts(token)) return nullptr;
        static constexpr lhal_if_v2_audio_ext_gain_t kGain{&Aw88298::gainGetRange, &Aw88298::gainSet, &Aw88298::gainGet,
                                                           &Aw88298::muteSet, &Aw88298::muteGet};
        static constexpr lhal_if_v2_audio_ext_power_t kPower{&Aw88298::powerSet, &Aw88298::sleepSet};
        if (ext_id == LHAL_IF_V2_AUDIO_EXT_GAIN) return &kGain;
        if (ext_id == LHAL_IF_V2_AUDIO_EXT_POWER) return &kPower;
        return nullptr;
    }

    detail::I2cRegHelper _i2c{};
    lhal_if::v2::AudioOutHandle _inner{};
    Aw88298Config _cfg{};
    uint16_t _active_rate_idx = 0u;
    uint8_t _vol_byte         = 0u;
    bool _muted               = false;
    bool _powered             = false;
    bool _sleeping            = false;
    bool _pa_on               = false;
    bool _pending_pa_off      = false;
    std::atomic<bool> _running{false};
    uint64_t _token = 0u;
};

}  // namespace lhal::v2::drivers::audio

#endif  // LHAL_V2_DRIVERS_AUDIO_AW88298_HPP_
