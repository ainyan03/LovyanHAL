// SPDX-License-Identifier: MIT
//
// Supported: ES8311 (hardware: M5Stack CoreP4X external MCLK, M5StopWatch MclkFromBclk).
//
// Standalone Everest Semiconductor ES8311 mono audio codec driver over
// `lhal_if::v2::I2cHandle` wrapping optional `AudioOutHandle` and/or
// `AudioInHandle` streams. Zero dependency on HAL internals or SDK headers.
#ifndef LHAL_V2_DRIVERS_AUDIO_ES8311_HPP_
#define LHAL_V2_DRIVERS_AUDIO_ES8311_HPP_

#include "detail.hpp"

#include <atomic>
#include <cstdint>

namespace lhal::v2::drivers::audio {

enum class Es8311ClockSource : uint8_t {
    /// Derive internal MCLK from BCLK (reg 0x01 = 0xB5/0xBA/0xBF, reg 0x02 = 0x18).
    MclkFromBclk = 0u,
    /// External MCLK supplied on MCLK pin (reg 0x01 = 0x3F, reg 0x02 = 0x00).
    ExternalMclk = 1u,
};

struct Es8311Config {
    uint16_t i2c_addr              = 0x18u;  ///< Default 0x18 (alt 0x19).
    uint32_t freq_hz               = 100000u;
    uint32_t lock_wait_us          = 50000u;
    uint8_t i2c_retries            = 2u;
    Es8311ClockSource clock_source = Es8311ClockSource::MclkFromBclk;
    /// Default DAC digital volume in 0.01 dB (0xBF == 0 dB, 0xCB == +6 dB, 0.5 dB/step).
    int16_t default_dac_centi_db = 0;
    /// Default ADC digital volume in 0.01 dB (0xBF == 0 dB, 0xCB == +6 dB, 0.5 dB/step).
    int16_t default_adc_centi_db = 0;
    /// Analog microphone PGA gain code (0..10 -> 0..+30 dB, 3 dB/step) for reg 0x14.
    uint8_t adc_pga_gain_code = 0u;
    /// Reg 0x1C value (0x6A = EQ bypass + DC cancel; 0x64 = dynamic HPF stage-2 coeff 4).
    uint8_t adc_hpf_reg1c = 0x6Au;
    /// Keep shared audio rail powered on stop() so peer codecs or armed capture state survive.
    bool keep_rail_powered = false;
    /// Delay after asserting `hooks.set_rail(true)` before I2C codec writes.
    uint32_t rail_settle_ms = 10u;
    /// Re-write SYSTEM(0x0D)=0x01 three times (+30/+60/+90 ms) after starting the
    /// I2S capture clock so the capture path reliably arms.
    bool post_clock_capture_arm = false;
    AudioDriverHooks hooks{};
};

/// Everest Semiconductor ES8311 mono codec (full-duplex I2S DAC + ADC).
/// Playback and capture handles remain independently stoppable; stopping one
/// direction preserves the opposite direction's clocks and shared rail.
class Es8311 {
public:
    static constexpr uint16_t kDefaultAddr0    = 0x18u;
    static constexpr uint16_t kDefaultAddr1    = 0x19u;
    static constexpr uint16_t kChipId          = 0x8311u;
    static constexpr int16_t kMinGainCentiDb   = -9550;
    static constexpr int16_t kMaxGainCentiDb   = 3200;
    static constexpr uint16_t kGainStepCentiDb = 50u;
    static constexpr uint16_t kGainStepCount   = 256u;
    static constexpr uint8_t kRegReset         = 0x00u;
    static constexpr uint8_t kRegClkMgr01      = 0x01u;
    static constexpr uint8_t kRegClkMgr02      = 0x02u;
    static constexpr uint8_t kRegSdpIn09       = 0x09u;
    static constexpr uint8_t kRegSdpOut0A      = 0x0Au;
    static constexpr uint8_t kRegSys0D         = 0x0Du;
    static constexpr uint8_t kRegSys0E         = 0x0Eu;
    static constexpr uint8_t kRegSys12         = 0x12u;
    static constexpr uint8_t kRegSys13         = 0x13u;
    static constexpr uint8_t kRegAdcPga14      = 0x14u;
    static constexpr uint8_t kRegAdc15         = 0x15u;
    static constexpr uint8_t kRegAdcVol17      = 0x17u;
    static constexpr uint8_t kRegAdcEq1C       = 0x1Cu;
    static constexpr uint8_t kRegDacMute31     = 0x31u;
    static constexpr uint8_t kRegDacVol32      = 0x32u;
    static constexpr uint8_t kRegDacEq37       = 0x37u;
    static constexpr uint8_t kRegChipId1       = 0xFDu;
    static constexpr uint8_t kRegChipId2       = 0xFEu;
    static constexpr uint8_t kDacMuteMask      = 0x60u;

    Es8311()                         = default;
    Es8311(const Es8311&)            = delete;
    Es8311& operator=(const Es8311&) = delete;
    ~Es8311()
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
        // 0x00 = -95.5 dB, 0xBF (191) = 0 dB, 0xFF (255) = +32.0 dB (50 centi-dB/step).
        const int32_t shifted = static_cast<int32_t>(clamped) - static_cast<int32_t>(kMinGainCentiDb);
        const int32_t step    = (shifted + 25) / 50;
        if (step <= 0) return 0u;
        if (step >= 255) return 255u;
        return static_cast<uint8_t>(step);
    }

    static constexpr int16_t regToGainCentiDb(uint8_t reg_val) noexcept
    {
        return static_cast<int16_t>(static_cast<int32_t>(kMinGainCentiDb) + static_cast<int32_t>(reg_val) * 50);
    }

    lhal_if_v2_status_t begin(lhal_if::v2::I2cHandle i2c, lhal_if::v2::AudioOutHandle inner_out,
                              lhal_if::v2::AudioInHandle inner_in, const Es8311Config& cfg = {}) noexcept
    {
        if (!i2c.valid() || cfg.i2c_addr > 0x7Fu || (!inner_out.valid() && !inner_in.valid()) ||
            cfg.adc_pga_gain_code > 10u) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        end();
        detail::I2cRegHelper i2c_dev{};
        auto st = i2c_dev.begin(i2c, cfg.i2c_addr, cfg.freq_hz, cfg.lock_wait_us);
        if (st != LHAL_IF_V2_OK) {
            return st;
        }
        if (cfg.hooks.set_rail != nullptr) {
            st = detail::setRail(cfg.hooks, true);
            if (st != LHAL_IF_V2_OK) {
                return st;
            }
            detail::delayMs(cfg.hooks, cfg.rail_settle_ms);
        }
        uint16_t chip_id = 0u;
        st               = readChipIdImpl(i2c_dev, &chip_id);
        if (st != LHAL_IF_V2_OK) {
            if (!cfg.keep_rail_powered) {
                (void)detail::setRail(cfg.hooks, false);
            }
            return st;
        }
        if (chip_id != kChipId) {
            if (!cfg.keep_rail_powered) {
                (void)detail::setRail(cfg.hooks, false);
            }
            return LHAL_IF_V2_DEVICE_MISMATCH;
        }
        _i2c           = i2c_dev;
        _inner_out     = inner_out;
        _inner_in      = inner_in;
        _cfg           = cfg;
        _dac_gain_reg  = gainCentiDbToReg(cfg.default_dac_centi_db);
        _adc_gain_reg  = gainCentiDbToReg(cfg.default_adc_centi_db);
        _dac_muted     = false;
        _adc_muted     = false;
        _out_running   = false;
        _in_running    = false;
        _out_sleeping  = false;
        _in_sleeping   = false;
        _out_powered   = true;
        _in_powered    = true;
        _capture_armed = false;
        _rail_on       = (cfg.hooks.set_rail != nullptr);
        _out_token     = inner_out.valid() ? detail::nextAudioDriverToken() : 0u;
        _in_token      = inner_in.valid() ? detail::nextAudioDriverToken() : 0u;
        return LHAL_IF_V2_OK;
    }

    void end() noexcept
    {
        const uint64_t had_out = _out_token;
        const uint64_t had_in  = _in_token;
        _out_token             = 0u;
        _in_token              = 0u;
        if (had_out == 0u && had_in == 0u) {
            return;
        }
        if (_out_running) {
            (void)detail::setPa(_cfg.hooks, false);
            (void)_i2c.writeReg8(kRegSys12, 0x02u);
            bool stopped = false;
            (void)_inner_out.stop(&stopped, LHAL_IF_V2_AUDIO_STOP_NONE);
            _out_running = false;
        }
        if (_in_running) {
            bool stopped = false;
            (void)_inner_in.stop(&stopped, LHAL_IF_V2_AUDIO_STOP_NONE);
            (void)_i2c.writeReg8(kRegSys0E, 0x6Au);
            _in_running = false;
        }
        if (!_cfg.keep_rail_powered && _rail_on) {
            (void)_i2c.writeReg8(kRegSys0D, 0xFCu);
            (void)_i2c.writeReg8(kRegReset, 0x00u);
            (void)detail::setRail(_cfg.hooks, false);
            _rail_on = false;
        }
        _inner_out      = {};
        _inner_in       = {};
        _capture_armed  = false;
        _pending_pa_off = false;
    }

    lhal_if_v2_status_t readChipId(uint16_t* out_id) const noexcept
    {
        if (!_i2c.isBound()) {
            return LHAL_IF_V2_CLOSED;
        }
        return readChipIdImpl(_i2c, out_id);
    }

    lhal_if::v2::AudioOutHandle audioOutHandle() noexcept
    {
        static constexpr lhal_if_v2_audio_out_ops_t kOps{&Es8311::outGetInfo,        &Es8311::outStart,
                                                         &Es8311::outStop,           &Es8311::outWrite,
                                                         &Es8311::outWritableFrames, &Es8311::outQueryExt};
        return lhal_if_v2_audio_out_handle_t{this, &kOps, _out_token};
    }

    lhal_if::v2::AudioInHandle audioInHandle() noexcept
    {
        static constexpr lhal_if_v2_audio_in_ops_t kOps{&Es8311::inGetInfo,        &Es8311::inStart,
                                                        &Es8311::inStop,           &Es8311::inRead,
                                                        &Es8311::inReadableFrames, &Es8311::inQueryExt};
        return lhal_if_v2_audio_in_handle_t{this, &kOps, _in_token};
    }

    lhal_if_v2_status_t setDacGainCentiDb(int16_t centi_db, int16_t* out_applied = nullptr) noexcept
    {
        if (_out_token == 0u) return LHAL_IF_V2_CLOSED;
        detail::CallbackLockGuard lock{_cfg.hooks};
        if (!lock.locked()) return LHAL_IF_V2_BUSY;
        return setDacGainLocked(centi_db, out_applied);
    }

    lhal_if_v2_status_t setDacMute(bool muted) noexcept
    {
        if (_out_token == 0u) return LHAL_IF_V2_CLOSED;
        detail::CallbackLockGuard lock{_cfg.hooks};
        if (!lock.locked()) return LHAL_IF_V2_BUSY;
        return setDacMuteLocked(muted);
    }

    lhal_if_v2_status_t setAdcGainCentiDb(int16_t centi_db, int16_t* out_applied = nullptr) noexcept
    {
        if (_in_token == 0u) return LHAL_IF_V2_CLOSED;
        detail::CallbackLockGuard lock{_cfg.hooks};
        if (!lock.locked()) return LHAL_IF_V2_BUSY;
        return setAdcGainLocked(centi_db, out_applied);
    }

    lhal_if_v2_status_t setAdcMute(bool muted) noexcept
    {
        if (_in_token == 0u) return LHAL_IF_V2_CLOSED;
        detail::CallbackLockGuard lock{_cfg.hooks};
        if (!lock.locked()) return LHAL_IF_V2_BUSY;
        return setAdcMuteLocked(muted);
    }

    lhal_if_v2_status_t setAdcPgaGainCode(uint8_t code) noexcept
    {
        if (_in_token == 0u) return LHAL_IF_V2_CLOSED;
        if (code > 10u) return LHAL_IF_V2_INVALID_ARGUMENT;
        detail::CallbackLockGuard lock{_cfg.hooks};
        if (!lock.locked()) return LHAL_IF_V2_BUSY;
        _cfg.adc_pga_gain_code = code;
        if (!_in_running) {
            return LHAL_IF_V2_OK;
        }
        return _i2c.writeReg8(kRegAdcPga14, static_cast<uint8_t>(0x10u | code));
    }

private:
    static lhal_if_v2_status_t readChipIdImpl(const detail::I2cRegHelper& dev, uint16_t* out_id) noexcept
    {
        if (out_id == nullptr) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        uint8_t id1 = 0u;
        uint8_t id2 = 0u;
        auto st     = dev.readReg8(kRegChipId1, &id1);
        if (st != LHAL_IF_V2_OK) return st;
        st = dev.readReg8(kRegChipId2, &id2);
        if (st != LHAL_IF_V2_OK) return st;
        *out_id = static_cast<uint16_t>((static_cast<uint16_t>(id1) << 8) | id2);
        return LHAL_IF_V2_OK;
    }

    bool acceptsOut(uint64_t token) const noexcept
    {
        return token != 0u && _out_token == token;
    }

    bool acceptsIn(uint64_t token) const noexcept
    {
        return token != 0u && _in_token == token;
    }

    uint8_t clockReg01(bool dac_on, bool adc_on) const noexcept
    {
        if (_cfg.clock_source == Es8311ClockSource::ExternalMclk) {
            return 0x3Fu;
        }
        if (dac_on && adc_on) return 0xBFu;
        if (adc_on) return 0xBAu;
        return 0xB5u;
    }

    uint8_t clockReg02() const noexcept
    {
        return (_cfg.clock_source == Es8311ClockSource::ExternalMclk) ? 0x00u : 0x18u;
    }

    lhal_if_v2_status_t setDacGainLocked(int16_t centi_db, int16_t* out_applied) noexcept
    {
        const uint8_t reg_val = gainCentiDbToReg(centi_db);
        if ((_cfg.hooks.set_rail == nullptr || _rail_on) && (_out_running || _out_powered)) {
            const auto st = _i2c.writeReg8(kRegDacVol32, reg_val);
            if (st != LHAL_IF_V2_OK) return st;
        }
        _dac_gain_reg = reg_val;
        if (out_applied != nullptr) {
            *out_applied = regToGainCentiDb(reg_val);
        }
        return LHAL_IF_V2_OK;
    }

    lhal_if_v2_status_t setDacMuteLocked(bool muted) noexcept
    {
        if ((_cfg.hooks.set_rail == nullptr || _rail_on) && (_out_running || _out_powered)) {
            const auto st = _i2c.modifyReg8(kRegDacMute31, kDacMuteMask, muted ? kDacMuteMask : 0u);
            if (st != LHAL_IF_V2_OK) return st;
        }
        _dac_muted = muted;
        return LHAL_IF_V2_OK;
    }

    lhal_if_v2_status_t setAdcGainLocked(int16_t centi_db, int16_t* out_applied) noexcept
    {
        const uint8_t reg_val = gainCentiDbToReg(centi_db);
        if (!_adc_muted && (_cfg.hooks.set_rail == nullptr || _rail_on) && (_in_running || _in_powered)) {
            const auto st = _i2c.writeReg8(kRegAdcVol17, reg_val);
            if (st != LHAL_IF_V2_OK) return st;
        }
        _adc_gain_reg = reg_val;
        if (out_applied != nullptr) {
            *out_applied = regToGainCentiDb(reg_val);
        }
        return LHAL_IF_V2_OK;
    }

    lhal_if_v2_status_t setAdcMuteLocked(bool muted) noexcept
    {
        if ((_cfg.hooks.set_rail == nullptr || _rail_on) && (_in_running || _in_powered)) {
            const auto st = _i2c.writeReg8(kRegAdcVol17, muted ? 0x00u : _adc_gain_reg);
            if (st != LHAL_IF_V2_OK) return st;
        }
        _adc_muted = muted;
        return LHAL_IF_V2_OK;
    }

    lhal_if_v2_status_t ensureRailOnLocked() noexcept
    {
        if (_cfg.hooks.set_rail == nullptr || _rail_on) {
            return LHAL_IF_V2_OK;
        }
        const auto st = detail::setRail(_cfg.hooks, true);
        if (st != LHAL_IF_V2_OK) {
            return st;
        }
        _rail_on = true;
        detail::delayMs(_cfg.hooks, _cfg.rail_settle_ms);
        return LHAL_IF_V2_OK;
    }

    lhal_if_v2_status_t maybePowerDownRailLocked() noexcept
    {
        if (_cfg.keep_rail_powered || _cfg.hooks.set_rail == nullptr || _out_running || _in_running) {
            return LHAL_IF_V2_OK;
        }
        (void)_i2c.writeReg8(kRegSys0D, 0xFCu);
        (void)_i2c.writeReg8(kRegReset, 0x00u);
        _capture_armed     = false;
        const auto rail_st = detail::setRail(_cfg.hooks, false);
        if (rail_st == LHAL_IF_V2_OK) {
            _rail_on     = false;
            _out_powered = false;
            _in_powered  = false;
        }
        return rail_st;
    }

    lhal_if_v2_status_t writeDacStartLocked(bool adc_active) noexcept
    {
        if (!adc_active) {
            const auto st = _i2c.writeReg8(kRegReset, 0x80u);
            if (st != LHAL_IF_V2_OK) return st;
        }
        const detail::I2cRegHelper::RegPair seq[] = {
            {kRegClkMgr01, clockReg01(true, adc_active)},
            {kRegClkMgr02, clockReg02()},
            {kRegSdpIn09, 0x0Cu},  // 16-bit I2S (bits [4:2]=3)
            {kRegSys0D, 0x01u},
            {kRegSys12, 0x00u},
            {kRegSys13, 0x10u},
            {kRegDacMute31, _dac_muted ? kDacMuteMask : uint8_t{0x00u}},
            {kRegDacVol32, _dac_gain_reg},
            {kRegDacEq37, 0x08u},
        };
        return _i2c.writePairs(seq, sizeof(seq) / sizeof(seq[0]), _cfg.hooks, _cfg.i2c_retries);
    }

    lhal_if_v2_status_t writeAdcStartLocked(bool dac_active) noexcept
    {
        if (!dac_active) {
            const auto st = _i2c.writeReg8(kRegReset, 0x80u);
            if (st != LHAL_IF_V2_OK) return st;
        }
        const detail::I2cRegHelper::RegPair seq[] = {
            {kRegClkMgr01, clockReg01(dac_active, true)},
            {kRegClkMgr02, clockReg02()},
            {kRegSdpOut0A, 0x0Cu},  // 16-bit I2S (bits [4:2]=3)
            {kRegSys0D, 0x01u},
            {kRegSys0E, 0x02u},
            {kRegAdcPga14, static_cast<uint8_t>(0x10u | (_cfg.adc_pga_gain_code & 0x0Fu))},
            {kRegAdc15, 0x40u},
            {kRegAdcVol17, _adc_muted ? uint8_t{0x00u} : _adc_gain_reg},
            {kRegAdcEq1C, _cfg.adc_hpf_reg1c},
        };
        return _i2c.writePairs(seq, sizeof(seq) / sizeof(seq[0]), _cfg.hooks, _cfg.i2c_retries);
    }

    // --- Output ops ---
    static lhal_if_v2_status_t outGetInfo(void* ctx, uint64_t token, lhal_if_v2_audio_info_t* out_info) noexcept
    {
        auto* self = static_cast<Es8311*>(ctx);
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
        auto* self = static_cast<Es8311*>(ctx);
        if (self == nullptr || !self->acceptsOut(token)) return LHAL_IF_V2_CLOSED;
        if (!detail::isValidAudioFormat(format)) return LHAL_IF_V2_INVALID_ARGUMENT;
        detail::CallbackLockGuard lock{self->_cfg.hooks};
        if (!lock.locked()) return LHAL_IF_V2_BUSY;
        if (self->_out_running) return LHAL_IF_V2_INVALID_STATE;
        auto st = self->ensureRailOnLocked();
        if (st != LHAL_IF_V2_OK) return st;
        st = self->_inner_out.start(*format);
        if (st != LHAL_IF_V2_OK) {
            (void)self->maybePowerDownRailLocked();
            return st;
        }
        st = self->writeDacStartLocked(self->_in_running);
        if (st != LHAL_IF_V2_OK) {
            if (self->_in_running) {
                (void)self->_i2c.writeReg8(kRegClkMgr01, self->clockReg01(false, true));
            }
            bool stopped = false;
            (void)self->_inner_out.stop(&stopped, LHAL_IF_V2_AUDIO_STOP_NONE);
            (void)self->maybePowerDownRailLocked();
            return st;
        }
        st = detail::setPa(self->_cfg.hooks, true);
        if (st != LHAL_IF_V2_OK) {
            (void)detail::setPa(self->_cfg.hooks, false);
            (void)self->_i2c.writeReg8(kRegSys12, 0x02u);
            if (self->_in_running) {
                (void)self->_i2c.writeReg8(kRegClkMgr01, self->clockReg01(false, true));
            }
            bool stopped = false;
            (void)self->_inner_out.stop(&stopped, LHAL_IF_V2_AUDIO_STOP_NONE);
            (void)self->maybePowerDownRailLocked();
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
        auto* self = static_cast<Es8311*>(ctx);
        if (self == nullptr || !self->acceptsOut(token)) return LHAL_IF_V2_CLOSED;
        if (flags != LHAL_IF_V2_AUDIO_STOP_NONE) return LHAL_IF_V2_INVALID_ARGUMENT;
        detail::CallbackLockGuard lock{self->_cfg.hooks};
        if (!lock.locked()) return LHAL_IF_V2_BUSY;
        if (!self->_out_running) return LHAL_IF_V2_INVALID_STATE;

        lhal_if_v2_status_t err = detail::setPa(self->_cfg.hooks, false);
        if (err != LHAL_IF_V2_OK && !detail::isPermanentHookError(err)) {
            self->_pending_pa_off = true;
            return err;
        }
        bool inner_stopped = false;
        const auto stop_st = self->_inner_out.stop(&inner_stopped, flags);
        if (!inner_stopped && stop_st != LHAL_IF_V2_CLOSED) {
            (void)detail::setPa(self->_cfg.hooks, true);
            self->_pending_pa_off = false;
            return stop_st != LHAL_IF_V2_OK ? stop_st : LHAL_IF_V2_INVALID_STATE;
        }
        if (err == LHAL_IF_V2_OK) err = stop_st;
        const auto dac_st = self->_i2c.writeReg8(kRegSys12, 0x02u);
        if (err == LHAL_IF_V2_OK) err = dac_st;
        if (self->_in_running) {
            (void)self->_i2c.writeReg8(kRegClkMgr01, self->clockReg01(false, true));
        } else if (!self->_cfg.keep_rail_powered) {
            (void)self->_i2c.writeReg8(kRegSys0D, 0xFCu);
            (void)self->_i2c.writeReg8(kRegReset, 0x00u);
            self->_capture_armed = false;
        }
        self->_pending_pa_off = false;
        self->_out_running    = false;
        const auto rail_st    = self->maybePowerDownRailLocked();
        if (err == LHAL_IF_V2_OK) err = rail_st;
        if (out_stopped != nullptr) *out_stopped = 1u;
        return err;
    }

    static lhal_if_v2_status_t outWrite(void* ctx, uint64_t token, const void* frames, size_t frame_count,
                                        uint32_t timeout_us, size_t* out_frames) noexcept
    {
        if (out_frames != nullptr) *out_frames = 0u;
        auto* self = static_cast<Es8311*>(ctx);
        if (self == nullptr || !self->acceptsOut(token)) return LHAL_IF_V2_CLOSED;
        if (!self->_out_running || self->_pending_pa_off) return LHAL_IF_V2_INVALID_STATE;
        return self->_inner_out.write(frames, frame_count, timeout_us, out_frames);
    }

    static lhal_if_v2_status_t outWritableFrames(void* ctx, uint64_t token, size_t* out_frames) noexcept
    {
        if (out_frames != nullptr) *out_frames = 0u;
        auto* self = static_cast<Es8311*>(ctx);
        if (self == nullptr || !self->acceptsOut(token)) return LHAL_IF_V2_CLOSED;
        if (out_frames == nullptr) return LHAL_IF_V2_INVALID_ARGUMENT;
        return self->_inner_out.writableFrames(*out_frames);
    }

    static lhal_if_v2_status_t outGainGetRange(void* ctx, uint64_t token,
                                               lhal_if_v2_audio_gain_range_t* out_range) noexcept
    {
        auto* self = static_cast<Es8311*>(ctx);
        if (self == nullptr || !self->acceptsOut(token)) return LHAL_IF_V2_CLOSED;
        if (out_range == nullptr) return LHAL_IF_V2_INVALID_ARGUMENT;
        *out_range = {kMinGainCentiDb, kMaxGainCentiDb, kGainStepCentiDb, kGainStepCount};
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t outGainSet(void* ctx, uint64_t token, int16_t centi_db, int16_t* out_applied) noexcept
    {
        auto* self = static_cast<Es8311*>(ctx);
        if (self == nullptr || !self->acceptsOut(token)) return LHAL_IF_V2_CLOSED;
        detail::CallbackLockGuard lock{self->_cfg.hooks};
        if (!lock.locked()) return LHAL_IF_V2_BUSY;
        return self->setDacGainLocked(centi_db, out_applied);
    }

    static lhal_if_v2_status_t outGainGet(void* ctx, uint64_t token, int16_t* out_centi_db) noexcept
    {
        auto* self = static_cast<Es8311*>(ctx);
        if (self == nullptr || !self->acceptsOut(token)) return LHAL_IF_V2_CLOSED;
        if (out_centi_db == nullptr) return LHAL_IF_V2_INVALID_ARGUMENT;
        *out_centi_db = regToGainCentiDb(self->_dac_gain_reg);
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t outMuteSet(void* ctx, uint64_t token, uint8_t muted) noexcept
    {
        auto* self = static_cast<Es8311*>(ctx);
        if (self == nullptr || !self->acceptsOut(token)) return LHAL_IF_V2_CLOSED;
        detail::CallbackLockGuard lock{self->_cfg.hooks};
        if (!lock.locked()) return LHAL_IF_V2_BUSY;
        return self->setDacMuteLocked(muted != 0u);
    }

    static lhal_if_v2_status_t outMuteGet(void* ctx, uint64_t token, uint8_t* out_muted) noexcept
    {
        auto* self = static_cast<Es8311*>(ctx);
        if (self == nullptr || !self->acceptsOut(token)) return LHAL_IF_V2_CLOSED;
        if (out_muted == nullptr) return LHAL_IF_V2_INVALID_ARGUMENT;
        *out_muted = self->_dac_muted ? 1u : 0u;
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t outPowerSet(void* ctx, uint64_t token, uint8_t on) noexcept
    {
        auto* self = static_cast<Es8311*>(ctx);
        if (self == nullptr || !self->acceptsOut(token)) return LHAL_IF_V2_CLOSED;
        detail::CallbackLockGuard lock{self->_cfg.hooks};
        if (!lock.locked()) return LHAL_IF_V2_BUSY;
        if (on == 0u && (self->_out_running || self->_in_running)) return LHAL_IF_V2_INVALID_STATE;
        if (on != 0u) {
            const auto st = self->ensureRailOnLocked();
            if (st != LHAL_IF_V2_OK) return st;
            self->_out_powered = true;
            return self->_i2c.writeReg8(kRegSys12, 0x00u);
        }
        if (self->_cfg.hooks.set_rail != nullptr && !self->_rail_on) {
            self->_out_powered = false;
            return LHAL_IF_V2_OK;
        }
        auto st            = self->_i2c.writeReg8(kRegSys12, 0x02u);
        self->_out_powered = false;
        const auto rail_st = self->maybePowerDownRailLocked();
        if (st == LHAL_IF_V2_OK) st = rail_st;
        return st;
    }

    static lhal_if_v2_status_t outSleepSet(void* ctx, uint64_t token, uint8_t sleep) noexcept
    {
        auto* self = static_cast<Es8311*>(ctx);
        if (self == nullptr || !self->acceptsOut(token)) return LHAL_IF_V2_CLOSED;
        detail::CallbackLockGuard lock{self->_cfg.hooks};
        if (!lock.locked()) return LHAL_IF_V2_BUSY;
        if (sleep != 0u && self->_out_running) return LHAL_IF_V2_INVALID_STATE;
        if (self->_cfg.hooks.set_rail != nullptr && !self->_rail_on) {
            self->_out_sleeping = (sleep != 0u);
            return LHAL_IF_V2_OK;
        }
        const auto st = self->_i2c.writeReg8(kRegSys12, sleep != 0u ? 0x02u : 0x00u);
        if (st == LHAL_IF_V2_OK) self->_out_sleeping = (sleep != 0u);
        return st;
    }

    static const void* outQueryExt(void* ctx, uint64_t token, uint32_t ext_id) noexcept
    {
        auto* self = static_cast<Es8311*>(ctx);
        if (self == nullptr || !self->acceptsOut(token)) return nullptr;
        static constexpr lhal_if_v2_audio_ext_gain_t kGain{&Es8311::outGainGetRange, &Es8311::outGainSet,
                                                           &Es8311::outGainGet, &Es8311::outMuteSet,
                                                           &Es8311::outMuteGet};
        static constexpr lhal_if_v2_audio_ext_power_t kPower{&Es8311::outPowerSet, &Es8311::outSleepSet};
        if (ext_id == LHAL_IF_V2_AUDIO_EXT_GAIN) return &kGain;
        if (ext_id == LHAL_IF_V2_AUDIO_EXT_POWER) return &kPower;
        return nullptr;
    }

    // --- Input ops ---
    static lhal_if_v2_status_t inGetInfo(void* ctx, uint64_t token, lhal_if_v2_audio_info_t* out_info) noexcept
    {
        auto* self = static_cast<Es8311*>(ctx);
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
        auto* self = static_cast<Es8311*>(ctx);
        if (self == nullptr || !self->acceptsIn(token)) return LHAL_IF_V2_CLOSED;
        if (!detail::isValidAudioFormat(format)) return LHAL_IF_V2_INVALID_ARGUMENT;
        detail::CallbackLockGuard lock{self->_cfg.hooks};
        if (!lock.locked()) return LHAL_IF_V2_BUSY;
        if (self->_in_running) return LHAL_IF_V2_INVALID_STATE;
        auto st = self->ensureRailOnLocked();
        if (st != LHAL_IF_V2_OK) return st;
        st = self->writeAdcStartLocked(self->_out_running);
        if (st != LHAL_IF_V2_OK) {
            if (self->_out_running) {
                (void)self->_i2c.writeReg8(kRegClkMgr01, self->clockReg01(true, false));
            }
            (void)self->maybePowerDownRailLocked();
            return st;
        }
        st = self->_inner_in.start(*format);
        if (st != LHAL_IF_V2_OK) {
            (void)self->_i2c.writeReg8(kRegSys0E, 0x6Au);
            if (self->_out_running) {
                (void)self->_i2c.writeReg8(kRegClkMgr01, self->clockReg01(true, false));
            }
            (void)self->maybePowerDownRailLocked();
            return st;
        }
        if (self->_cfg.post_clock_capture_arm && !self->_capture_armed) {
            // ES8311 arms its capture path only when SYSTEM(0x0D)=0x01 is written
            // after the I2S clock is running (~+25 ms minimum; write at +30/+60/+90 ms).
            bool all_ok = true;
            for (int i = 0; i < 3; ++i) {
                detail::delayMs(self->_cfg.hooks, 30u);
                if (self->_i2c.writeReg8(kRegSys0D, 0x01u) != LHAL_IF_V2_OK) {
                    all_ok = false;
                    break;
                }
            }
            if (!all_ok) {
                self->_capture_armed = false;
                bool stopped         = false;
                (void)self->_inner_in.stop(&stopped, LHAL_IF_V2_AUDIO_STOP_NONE);
                (void)self->_i2c.writeReg8(kRegSys0E, 0x6Au);
                if (self->_out_running) {
                    (void)self->_i2c.writeReg8(kRegClkMgr01, self->clockReg01(true, false));
                }
                (void)self->maybePowerDownRailLocked();
                return LHAL_IF_V2_IO_ERROR;
            }
            self->_capture_armed = true;
        }
        self->_in_powered  = true;
        self->_in_sleeping = false;
        self->_in_running  = true;
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t inStop(void* ctx, uint64_t token, uint32_t flags, uint8_t* out_stopped) noexcept
    {
        if (out_stopped != nullptr) *out_stopped = 0u;
        auto* self = static_cast<Es8311*>(ctx);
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
        const auto adc_st    = self->_i2c.writeReg8(kRegSys0E, 0x6Au);
        self->_capture_armed = false;
        if (err == LHAL_IF_V2_OK) err = adc_st;
        if (self->_out_running) {
            (void)self->_i2c.writeReg8(kRegClkMgr01, self->clockReg01(true, false));
        } else if (!self->_cfg.keep_rail_powered) {
            (void)self->_i2c.writeReg8(kRegSys0D, 0xFCu);
            (void)self->_i2c.writeReg8(kRegReset, 0x00u);
        }
        self->_in_running  = false;
        const auto rail_st = self->maybePowerDownRailLocked();
        if (err == LHAL_IF_V2_OK) err = rail_st;
        if (out_stopped != nullptr) *out_stopped = 1u;
        return err;
    }

    static lhal_if_v2_status_t inRead(void* ctx, uint64_t token, void* frames, size_t frame_count, uint32_t timeout_us,
                                      size_t* out_frames) noexcept
    {
        if (out_frames != nullptr) *out_frames = 0u;
        auto* self = static_cast<Es8311*>(ctx);
        if (self == nullptr || !self->acceptsIn(token)) return LHAL_IF_V2_CLOSED;
        if (!self->_in_running) return LHAL_IF_V2_INVALID_STATE;
        return self->_inner_in.read(frames, frame_count, timeout_us, out_frames);
    }

    static lhal_if_v2_status_t inReadableFrames(void* ctx, uint64_t token, size_t* out_frames) noexcept
    {
        if (out_frames != nullptr) *out_frames = 0u;
        auto* self = static_cast<Es8311*>(ctx);
        if (self == nullptr || !self->acceptsIn(token)) return LHAL_IF_V2_CLOSED;
        if (out_frames == nullptr) return LHAL_IF_V2_INVALID_ARGUMENT;
        return self->_inner_in.readableFrames(*out_frames);
    }

    static lhal_if_v2_status_t inGainGetRange(void* ctx, uint64_t token,
                                              lhal_if_v2_audio_gain_range_t* out_range) noexcept
    {
        auto* self = static_cast<Es8311*>(ctx);
        if (self == nullptr || !self->acceptsIn(token)) return LHAL_IF_V2_CLOSED;
        if (out_range == nullptr) return LHAL_IF_V2_INVALID_ARGUMENT;
        *out_range = {kMinGainCentiDb, kMaxGainCentiDb, kGainStepCentiDb, kGainStepCount};
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t inGainSet(void* ctx, uint64_t token, int16_t centi_db, int16_t* out_applied) noexcept
    {
        auto* self = static_cast<Es8311*>(ctx);
        if (self == nullptr || !self->acceptsIn(token)) return LHAL_IF_V2_CLOSED;
        detail::CallbackLockGuard lock{self->_cfg.hooks};
        if (!lock.locked()) return LHAL_IF_V2_BUSY;
        return self->setAdcGainLocked(centi_db, out_applied);
    }

    static lhal_if_v2_status_t inGainGet(void* ctx, uint64_t token, int16_t* out_centi_db) noexcept
    {
        auto* self = static_cast<Es8311*>(ctx);
        if (self == nullptr || !self->acceptsIn(token)) return LHAL_IF_V2_CLOSED;
        if (out_centi_db == nullptr) return LHAL_IF_V2_INVALID_ARGUMENT;
        *out_centi_db = regToGainCentiDb(self->_adc_gain_reg);
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t inMuteSet(void* ctx, uint64_t token, uint8_t muted) noexcept
    {
        auto* self = static_cast<Es8311*>(ctx);
        if (self == nullptr || !self->acceptsIn(token)) return LHAL_IF_V2_CLOSED;
        detail::CallbackLockGuard lock{self->_cfg.hooks};
        if (!lock.locked()) return LHAL_IF_V2_BUSY;
        return self->setAdcMuteLocked(muted != 0u);
    }

    static lhal_if_v2_status_t inMuteGet(void* ctx, uint64_t token, uint8_t* out_muted) noexcept
    {
        auto* self = static_cast<Es8311*>(ctx);
        if (self == nullptr || !self->acceptsIn(token)) return LHAL_IF_V2_CLOSED;
        if (out_muted == nullptr) return LHAL_IF_V2_INVALID_ARGUMENT;
        *out_muted = self->_adc_muted ? 1u : 0u;
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t inPowerSet(void* ctx, uint64_t token, uint8_t on) noexcept
    {
        auto* self = static_cast<Es8311*>(ctx);
        if (self == nullptr || !self->acceptsIn(token)) return LHAL_IF_V2_CLOSED;
        detail::CallbackLockGuard lock{self->_cfg.hooks};
        if (!lock.locked()) return LHAL_IF_V2_BUSY;
        if (on == 0u && (self->_out_running || self->_in_running)) return LHAL_IF_V2_INVALID_STATE;
        if (on != 0u) {
            const auto st = self->ensureRailOnLocked();
            if (st != LHAL_IF_V2_OK) return st;
            self->_in_powered = true;
            return self->_i2c.writeReg8(kRegSys0E, 0x02u);
        }
        if (self->_cfg.hooks.set_rail != nullptr && !self->_rail_on) {
            self->_in_powered = false;
            return LHAL_IF_V2_OK;
        }
        auto st            = self->_i2c.writeReg8(kRegSys0E, 0x6Au);
        self->_in_powered  = false;
        const auto rail_st = self->maybePowerDownRailLocked();
        if (st == LHAL_IF_V2_OK) st = rail_st;
        return st;
    }

    static lhal_if_v2_status_t inSleepSet(void* ctx, uint64_t token, uint8_t sleep) noexcept
    {
        auto* self = static_cast<Es8311*>(ctx);
        if (self == nullptr || !self->acceptsIn(token)) return LHAL_IF_V2_CLOSED;
        detail::CallbackLockGuard lock{self->_cfg.hooks};
        if (!lock.locked()) return LHAL_IF_V2_BUSY;
        if (sleep != 0u && self->_in_running) return LHAL_IF_V2_INVALID_STATE;
        if (self->_cfg.hooks.set_rail != nullptr && !self->_rail_on) {
            self->_in_sleeping = (sleep != 0u);
            return LHAL_IF_V2_OK;
        }
        const auto st = self->_i2c.writeReg8(kRegSys0E, sleep != 0u ? 0x6Au : 0x02u);
        if (st == LHAL_IF_V2_OK) self->_in_sleeping = (sleep != 0u);
        return st;
    }

    static const void* inQueryExt(void* ctx, uint64_t token, uint32_t ext_id) noexcept
    {
        auto* self = static_cast<Es8311*>(ctx);
        if (self == nullptr || !self->acceptsIn(token)) return nullptr;
        static constexpr lhal_if_v2_audio_ext_gain_t kGain{&Es8311::inGainGetRange, &Es8311::inGainSet,
                                                           &Es8311::inGainGet, &Es8311::inMuteSet, &Es8311::inMuteGet};
        static constexpr lhal_if_v2_audio_ext_power_t kPower{&Es8311::inPowerSet, &Es8311::inSleepSet};
        if (ext_id == LHAL_IF_V2_AUDIO_EXT_GAIN) return &kGain;
        if (ext_id == LHAL_IF_V2_AUDIO_EXT_POWER) return &kPower;
        return nullptr;
    }

    detail::I2cRegHelper _i2c{};
    lhal_if::v2::AudioOutHandle _inner_out{};
    lhal_if::v2::AudioInHandle _inner_in{};
    Es8311Config _cfg{};
    uint8_t _dac_gain_reg = 0xBFu;
    uint8_t _adc_gain_reg = 0xBFu;
    bool _dac_muted       = false;
    bool _adc_muted       = false;
    bool _out_powered     = false;
    bool _in_powered      = false;
    bool _out_sleeping    = false;
    bool _in_sleeping     = false;
    bool _rail_on         = false;
    bool _capture_armed   = false;
    bool _pending_pa_off  = false;
    std::atomic<bool> _out_running{false};
    std::atomic<bool> _in_running{false};
    uint64_t _out_token = 0u;
    uint64_t _in_token  = 0u;
};

}  // namespace lhal::v2::drivers::audio

#endif  // LHAL_V2_DRIVERS_AUDIO_ES8311_HPP_
