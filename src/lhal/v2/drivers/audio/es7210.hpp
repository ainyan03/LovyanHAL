// SPDX-License-Identifier: MIT
//
// Supported: ES7210 (hardware: M5Stack CoreS3, Tab5, CoreP4X; host tests).
//
// Standalone Everest Semiconductor ES7210 4-channel audio ADC driver over
// `lhal_if::v2::I2cHandle` wrapping an `AudioInHandle`. Zero dependency on
// HAL internals or SDK headers.
#ifndef LHAL_V2_DRIVERS_AUDIO_ES7210_HPP_
#define LHAL_V2_DRIVERS_AUDIO_ES7210_HPP_

#include "detail.hpp"

#include <atomic>
#include <cstdint>

namespace lhal::v2::drivers::audio {

struct Es7210Config {
    uint16_t i2c_addr             = 0x40u;  ///< Default 0x40 (0x40..0x43).
    uint32_t freq_hz              = 400000u;
    uint32_t lock_wait_us         = 50000u;
    uint8_t i2c_retries           = 2u;
    uint8_t mic_mask              = 0x03u;  ///< Bit 0..3 = MIC1..MIC4 (default MIC1+MIC2).
    int16_t default_gain_centi_db = 3300;   ///< Default +33 dB (reg 0x1B).
    bool tdm_mode                 = false;
    bool keep_rail_powered        = false;
    uint32_t rail_settle_ms       = 10u;
    AudioDriverHooks hooks{};
};

/// Everest Semiconductor ES7210 4-channel audio ADC with discrete PGA gain
/// (0..37.5 dB, 15 non-uniform steps) and per-channel digital mute.
class Es7210 {
public:
    static constexpr uint16_t kDefaultAddr   = 0x40u;
    static constexpr uint16_t kChipId        = 0x7210u;
    static constexpr uint8_t kRegReset       = 0x00u;
    static constexpr uint8_t kRegClkOff      = 0x01u;
    static constexpr uint8_t kRegDigitalPdn  = 0x06u;
    static constexpr uint8_t kRegAdc34Mute   = 0x14u;
    static constexpr uint8_t kRegAdc12Mute   = 0x15u;
    static constexpr uint8_t kRegChipId1     = 0x3Du;
    static constexpr uint8_t kRegChipId0     = 0x3Eu;
    static constexpr uint8_t kRegMic1Gain    = 0x43u;
    static constexpr uint8_t kRegMic12Pdn    = 0x4Bu;
    static constexpr uint8_t kRegMic34Pdn    = 0x4Cu;
    static constexpr uint8_t kMicGainEnable  = 0x10u;
    static constexpr int16_t kMinGainCentiDb = 0;
    static constexpr int16_t kMaxGainCentiDb = 3750;
    static constexpr uint16_t kGainStepCount = 15u;

    static constexpr int16_t kGainTableCentiDb[kGainStepCount] = {
        0, 300, 600, 900, 1200, 1500, 1800, 2100, 2400, 2700, 3000, 3300, 3450, 3600, 3750,
    };

    Es7210()                         = default;
    Es7210(const Es7210&)            = delete;
    Es7210& operator=(const Es7210&) = delete;
    ~Es7210()
    {
        end();
    }

    static constexpr uint8_t gainCentiDbToIndex(int16_t centi_db) noexcept
    {
        uint8_t best_idx = 0u;
        int32_t best_err = (centi_db >= kGainTableCentiDb[0]) ? (static_cast<int32_t>(centi_db) - kGainTableCentiDb[0])
                                                              : (kGainTableCentiDb[0] - static_cast<int32_t>(centi_db));
        for (uint8_t i = 1u; i < kGainStepCount; ++i) {
            const int32_t err = (centi_db >= kGainTableCentiDb[i])
                                    ? (static_cast<int32_t>(centi_db) - kGainTableCentiDb[i])
                                    : (kGainTableCentiDb[i] - static_cast<int32_t>(centi_db));
            if (err < best_err) {
                best_err = err;
                best_idx = i;
            }
        }
        return best_idx;
    }

    static constexpr int16_t indexToGainCentiDb(uint8_t idx) noexcept
    {
        return (idx < kGainStepCount) ? kGainTableCentiDb[idx] : kGainTableCentiDb[kGainStepCount - 1u];
    }

    lhal_if_v2_status_t begin(lhal_if::v2::I2cHandle i2c, lhal_if::v2::AudioInHandle inner_in,
                              const Es7210Config& cfg = {}) noexcept
    {
        if (!i2c.valid() || !inner_in.valid() || cfg.i2c_addr > 0x7Fu || (cfg.mic_mask & 0x0Fu) == 0u) {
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
            if (st != LHAL_IF_V2_OK) return st;
            detail::delayMs(cfg.hooks, cfg.rail_settle_ms);
        }
        uint16_t chip_id = 0u;
        st               = readChipIdImpl(i2c_dev, &chip_id);
        if (st != LHAL_IF_V2_OK) {
            if (!cfg.keep_rail_powered) (void)detail::setRail(cfg.hooks, false);
            return st;
        }
        if (chip_id != kChipId) {
            if (!cfg.keep_rail_powered) (void)detail::setRail(cfg.hooks, false);
            return LHAL_IF_V2_DEVICE_MISMATCH;
        }
        _i2c      = i2c_dev;
        _inner    = inner_in;
        _cfg      = cfg;
        _gain_idx = gainCentiDbToIndex(cfg.default_gain_centi_db);
        _muted    = false;
        _powered  = true;
        _sleeping = false;
        _rail_on  = (cfg.hooks.set_rail != nullptr);
        _running.store(false, std::memory_order_release);
        _token = detail::nextAudioDriverToken();
        return LHAL_IF_V2_OK;
    }

    void end() noexcept
    {
        const uint64_t had = _token;
        _token             = 0u;
        if (had == 0u) return;
        if (_running.load(std::memory_order_acquire)) {
            bool stopped = false;
            (void)_inner.stop(&stopped, LHAL_IF_V2_AUDIO_STOP_NONE);
            (void)powerDownAdcRegs();
            _running.store(false, std::memory_order_release);
        }
        if (!_cfg.keep_rail_powered && _rail_on) {
            (void)detail::setRail(_cfg.hooks, false);
            _rail_on = false;
        }
        _inner = {};
    }

    lhal_if_v2_status_t readChipId(uint16_t* out_id) const noexcept
    {
        if (!_i2c.isBound()) return LHAL_IF_V2_CLOSED;
        return readChipIdImpl(_i2c, out_id);
    }

    lhal_if::v2::AudioInHandle handle() noexcept
    {
        static constexpr lhal_if_v2_audio_in_ops_t kOps{&Es7210::opGetInfo,        &Es7210::opStart,
                                                        &Es7210::opStop,           &Es7210::opRead,
                                                        &Es7210::opReadableFrames, &Es7210::opQueryExt};
        return lhal_if_v2_audio_in_handle_t{this, &kOps, _token};
    }

private:
    static lhal_if_v2_status_t readChipIdImpl(const detail::I2cRegHelper& dev, uint16_t* out_id) noexcept
    {
        if (out_id == nullptr) return LHAL_IF_V2_INVALID_ARGUMENT;
        uint8_t id1 = 0u;
        uint8_t id0 = 0u;
        auto st     = dev.readReg8(kRegChipId1, &id1);
        if (st != LHAL_IF_V2_OK) return st;
        st = dev.readReg8(kRegChipId0, &id0);
        if (st != LHAL_IF_V2_OK) return st;
        *out_id = static_cast<uint16_t>((static_cast<uint16_t>(id1) << 8) | id0);
        return LHAL_IF_V2_OK;
    }

    bool accepts(uint64_t token) const noexcept
    {
        return token != 0u && _token == token;
    }

    uint8_t micGainRegForChannel(uint8_t ch) const noexcept
    {
        if ((_cfg.mic_mask & static_cast<uint8_t>(1u << ch)) == 0u) {
            return 0x00u;
        }
        return static_cast<uint8_t>(kMicGainEnable | _gain_idx);
    }

    uint8_t muteReg12() const noexcept
    {
        return _muted ? 0x03u : 0x00u;
    }

    uint8_t muteReg34() const noexcept
    {
        return _muted ? 0x03u : 0x00u;
    }

    lhal_if_v2_status_t powerDownAdcRegs() const noexcept
    {
        const detail::I2cRegHelper::RegPair seq[] = {
            {kRegMic12Pdn, 0xFFu},
            {kRegMic34Pdn, 0xFFu},
            {kRegDigitalPdn, 0x07u},
            {kRegReset, 0xFFu},
        };
        return _i2c.writePairs(seq, sizeof(seq) / sizeof(seq[0]), _cfg.hooks, _cfg.i2c_retries);
    }

    lhal_if_v2_status_t initAdcRegs() const noexcept
    {
        const uint8_t mic12_pdn                   = ((_cfg.mic_mask & 0x03u) != 0u) ? 0x00u : 0xFFu;
        const uint8_t mic34_pdn                   = ((_cfg.mic_mask & 0x0Cu) != 0u) ? 0x00u : 0xFFu;
        const uint8_t sdp_iface2                  = _cfg.tdm_mode ? 0x02u : 0x00u;
        const detail::I2cRegHelper::RegPair seq[] = {
            {kRegReset, 0xFFu},
            {kRegReset, 0x41u},
            {kRegClkOff, 0x1Fu},
            {kRegDigitalPdn, 0x00u},
            {0x07u, 0x20u},  // ADC_OSR
            {0x08u, 0x10u},  // MODE_CFG: slave mode
            {0x09u, 0x30u},  // TCT0_CHPINI
            {0x0Au, 0x30u},  // TCT1_CHPINI
            {0x20u, 0x0Au},  // ADC34_HPF2
            {0x21u, 0x2Au},  // ADC34_HPF1
            {0x22u, 0x0Au},  // ADC12_HPF2
            {0x23u, 0x2Au},  // ADC12_HPF1
            {0x02u, 0xC1u},
            {0x04u, 0x01u},
            {0x05u, 0x00u},
            {0x11u, 0x60u},       // SDP_INTERFACE1: 16-bit I2S
            {0x12u, sdp_iface2},  // SDP_INTERFACE2: 0x00 normal, 0x02 TDM I2S/LJ
            {kRegAdc34Mute, muteReg34()},
            {kRegAdc12Mute, muteReg12()},
            {0x40u, 0x42u},  // ANALOG_SYS
            {0x41u, 0x70u},  // MICBIAS12
            {0x42u, 0x70u},  // MICBIAS34
            {static_cast<uint8_t>(kRegMic1Gain + 0u), micGainRegForChannel(0u)},
            {static_cast<uint8_t>(kRegMic1Gain + 1u), micGainRegForChannel(1u)},
            {static_cast<uint8_t>(kRegMic1Gain + 2u), micGainRegForChannel(2u)},
            {static_cast<uint8_t>(kRegMic1Gain + 3u), micGainRegForChannel(3u)},
            {0x47u, 0x00u},
            {0x48u, 0x00u},
            {0x49u, 0x00u},
            {0x4Au, 0x00u},
            {kRegMic12Pdn, mic12_pdn},
            {kRegMic34Pdn, mic34_pdn},
            {kRegClkOff, 0x14u},
        };
        return _i2c.writePairs(seq, sizeof(seq) / sizeof(seq[0]), _cfg.hooks, _cfg.i2c_retries);
    }

    static lhal_if_v2_status_t opGetInfo(void* ctx, uint64_t token, lhal_if_v2_audio_info_t* out_info) noexcept
    {
        auto* self = static_cast<Es7210*>(ctx);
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

    static lhal_if_v2_status_t opStart(void* ctx, uint64_t token, const lhal_if_v2_audio_format_t* format) noexcept
    {
        auto* self = static_cast<Es7210*>(ctx);
        if (self == nullptr || !self->accepts(token)) return LHAL_IF_V2_CLOSED;
        if (!detail::isValidAudioFormat(format)) return LHAL_IF_V2_INVALID_ARGUMENT;
        if (self->_running.load(std::memory_order_acquire)) return LHAL_IF_V2_INVALID_STATE;

        if (self->_cfg.hooks.set_rail != nullptr && !self->_rail_on) {
            const auto rail_st = detail::setRail(self->_cfg.hooks, true);
            if (rail_st != LHAL_IF_V2_OK) return rail_st;
            self->_rail_on = true;
            detail::delayMs(self->_cfg.hooks, self->_cfg.rail_settle_ms);
        }
        auto st = self->initAdcRegs();
        if (st != LHAL_IF_V2_OK) {
            (void)self->powerDownAdcRegs();
            if (!self->_cfg.keep_rail_powered && self->_rail_on) {
                (void)detail::setRail(self->_cfg.hooks, false);
                self->_rail_on = false;
            }
            return st;
        }
        st = self->_inner.start(*format);
        if (st != LHAL_IF_V2_OK) {
            (void)self->powerDownAdcRegs();
            if (!self->_cfg.keep_rail_powered && self->_rail_on) {
                (void)detail::setRail(self->_cfg.hooks, false);
                self->_rail_on = false;
            }
            return st;
        }
        self->_powered  = true;
        self->_sleeping = false;
        self->_running.store(true, std::memory_order_release);
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t opStop(void* ctx, uint64_t token, uint32_t flags, uint8_t* out_stopped) noexcept
    {
        if (out_stopped != nullptr) *out_stopped = 0u;
        auto* self = static_cast<Es7210*>(ctx);
        if (self == nullptr || !self->accepts(token)) return LHAL_IF_V2_CLOSED;
        if (flags != LHAL_IF_V2_AUDIO_STOP_NONE) return LHAL_IF_V2_INVALID_ARGUMENT;
        if (!self->_running.load(std::memory_order_acquire)) return LHAL_IF_V2_INVALID_STATE;

        bool inner_stopped      = false;
        lhal_if_v2_status_t err = self->_inner.stop(&inner_stopped, flags);
        if (!inner_stopped && err != LHAL_IF_V2_CLOSED) {
            return err != LHAL_IF_V2_OK ? err : LHAL_IF_V2_INVALID_STATE;
        }
        const auto pdn_st = self->powerDownAdcRegs();
        if (err == LHAL_IF_V2_OK) err = pdn_st;
        if (!self->_cfg.keep_rail_powered && self->_rail_on) {
            const auto rail_st = detail::setRail(self->_cfg.hooks, false);
            if (rail_st == LHAL_IF_V2_OK) {
                self->_rail_on = false;
                self->_powered = false;
            }
            if (err == LHAL_IF_V2_OK) err = rail_st;
        }
        self->_running.store(false, std::memory_order_release);
        if (out_stopped != nullptr) *out_stopped = 1u;
        return err;
    }

    static lhal_if_v2_status_t opRead(void* ctx, uint64_t token, void* frames, size_t frame_count, uint32_t timeout_us,
                                      size_t* out_frames) noexcept
    {
        if (out_frames != nullptr) *out_frames = 0u;
        auto* self = static_cast<Es7210*>(ctx);
        if (self == nullptr || !self->accepts(token)) return LHAL_IF_V2_CLOSED;
        if (!self->_running.load(std::memory_order_acquire)) return LHAL_IF_V2_INVALID_STATE;
        return self->_inner.read(frames, frame_count, timeout_us, out_frames);
    }

    static lhal_if_v2_status_t opReadableFrames(void* ctx, uint64_t token, size_t* out_frames) noexcept
    {
        if (out_frames != nullptr) *out_frames = 0u;
        auto* self = static_cast<Es7210*>(ctx);
        if (self == nullptr || !self->accepts(token)) return LHAL_IF_V2_CLOSED;
        if (out_frames == nullptr) return LHAL_IF_V2_INVALID_ARGUMENT;
        return self->_inner.readableFrames(*out_frames);
    }

    static lhal_if_v2_status_t gainGetRange(void* ctx, uint64_t token,
                                            lhal_if_v2_audio_gain_range_t* out_range) noexcept
    {
        auto* self = static_cast<Es7210*>(ctx);
        if (self == nullptr || !self->accepts(token)) return LHAL_IF_V2_CLOSED;
        if (out_range == nullptr) return LHAL_IF_V2_INVALID_ARGUMENT;
        *out_range = {kMinGainCentiDb, kMaxGainCentiDb, 0u, kGainStepCount};
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t gainSet(void* ctx, uint64_t token, int16_t centi_db, int16_t* out_applied) noexcept
    {
        auto* self = static_cast<Es7210*>(ctx);
        if (self == nullptr || !self->accepts(token)) return LHAL_IF_V2_CLOSED;
        const uint8_t next_idx = gainCentiDbToIndex(centi_db);
        if (self->_cfg.hooks.set_rail == nullptr || self->_rail_on) {
            const uint8_t reg_val = static_cast<uint8_t>(kMicGainEnable | next_idx);
            for (uint8_t ch = 0u; ch < 4u; ++ch) {
                if ((self->_cfg.mic_mask & static_cast<uint8_t>(1u << ch)) == 0u) continue;
                const auto st = self->_i2c.writeReg8(static_cast<uint8_t>(kRegMic1Gain + ch), reg_val);
                if (st != LHAL_IF_V2_OK) return st;
            }
        }
        self->_gain_idx = next_idx;
        if (out_applied != nullptr) {
            *out_applied = indexToGainCentiDb(next_idx);
        }
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t gainGet(void* ctx, uint64_t token, int16_t* out_centi_db) noexcept
    {
        auto* self = static_cast<Es7210*>(ctx);
        if (self == nullptr || !self->accepts(token)) return LHAL_IF_V2_CLOSED;
        if (out_centi_db == nullptr) return LHAL_IF_V2_INVALID_ARGUMENT;
        *out_centi_db = indexToGainCentiDb(self->_gain_idx);
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t muteSet(void* ctx, uint64_t token, uint8_t muted) noexcept
    {
        auto* self = static_cast<Es7210*>(ctx);
        if (self == nullptr || !self->accepts(token)) return LHAL_IF_V2_CLOSED;
        if (self->_cfg.hooks.set_rail == nullptr || self->_rail_on) {
            const uint8_t val = (muted != 0u) ? 0x03u : 0x00u;
            auto st           = self->_i2c.writeReg8(kRegAdc12Mute, val);
            if (st == LHAL_IF_V2_OK) st = self->_i2c.writeReg8(kRegAdc34Mute, val);
            if (st != LHAL_IF_V2_OK) return st;
        }
        self->_muted = (muted != 0u);
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t muteGet(void* ctx, uint64_t token, uint8_t* out_muted) noexcept
    {
        auto* self = static_cast<Es7210*>(ctx);
        if (self == nullptr || !self->accepts(token)) return LHAL_IF_V2_CLOSED;
        if (out_muted == nullptr) return LHAL_IF_V2_INVALID_ARGUMENT;
        *out_muted = self->_muted ? 1u : 0u;
        return LHAL_IF_V2_OK;
    }

    static lhal_if_v2_status_t powerSet(void* ctx, uint64_t token, uint8_t on) noexcept
    {
        auto* self = static_cast<Es7210*>(ctx);
        if (self == nullptr || !self->accepts(token)) return LHAL_IF_V2_CLOSED;
        if (self->_running.load(std::memory_order_acquire)) {
            return (on == 0u) ? LHAL_IF_V2_INVALID_STATE : LHAL_IF_V2_OK;
        }
        if (on != 0u) {
            if (self->_cfg.hooks.set_rail != nullptr && !self->_rail_on) {
                const auto rail_st = detail::setRail(self->_cfg.hooks, true);
                if (rail_st != LHAL_IF_V2_OK) return rail_st;
                self->_rail_on = true;
                detail::delayMs(self->_cfg.hooks, self->_cfg.rail_settle_ms);
            }
            const auto st = self->initAdcRegs();
            if (st == LHAL_IF_V2_OK) self->_powered = true;
            return st;
        }
        if (self->_cfg.hooks.set_rail != nullptr && !self->_rail_on) {
            self->_powered = false;
            return LHAL_IF_V2_OK;
        }
        auto st = self->powerDownAdcRegs();
        if (!self->_cfg.keep_rail_powered && self->_rail_on) {
            const auto rail_st = detail::setRail(self->_cfg.hooks, false);
            if (rail_st == LHAL_IF_V2_OK) {
                self->_rail_on = false;
                self->_powered = false;
            }
            if (st == LHAL_IF_V2_OK) st = rail_st;
            return st;
        }
        if (st == LHAL_IF_V2_OK) self->_powered = false;
        return st;
    }

    static lhal_if_v2_status_t sleepSet(void* ctx, uint64_t token, uint8_t sleep) noexcept
    {
        auto* self = static_cast<Es7210*>(ctx);
        if (self == nullptr || !self->accepts(token)) return LHAL_IF_V2_CLOSED;
        if (sleep != 0u && self->_running.load(std::memory_order_acquire)) return LHAL_IF_V2_INVALID_STATE;
        if (self->_cfg.hooks.set_rail != nullptr && !self->_rail_on) {
            self->_sleeping = (sleep != 0u);
            return LHAL_IF_V2_OK;
        }
        const auto st = self->_i2c.writeReg8(kRegDigitalPdn, sleep != 0u ? 0x07u : 0x00u);
        if (st == LHAL_IF_V2_OK) self->_sleeping = (sleep != 0u);
        return st;
    }

    static const void* opQueryExt(void* ctx, uint64_t token, uint32_t ext_id) noexcept
    {
        auto* self = static_cast<Es7210*>(ctx);
        if (self == nullptr || !self->accepts(token)) return nullptr;
        static constexpr lhal_if_v2_audio_ext_gain_t kGain{&Es7210::gainGetRange, &Es7210::gainSet, &Es7210::gainGet,
                                                           &Es7210::muteSet, &Es7210::muteGet};
        static constexpr lhal_if_v2_audio_ext_power_t kPower{&Es7210::powerSet, &Es7210::sleepSet};
        if (ext_id == LHAL_IF_V2_AUDIO_EXT_GAIN) return &kGain;
        if (ext_id == LHAL_IF_V2_AUDIO_EXT_POWER) return &kPower;
        return nullptr;
    }

    detail::I2cRegHelper _i2c{};
    lhal_if::v2::AudioInHandle _inner{};
    Es7210Config _cfg{};
    uint8_t _gain_idx = 0x0Bu;  // +33 dB default
    bool _muted       = false;
    bool _powered     = false;
    bool _sleeping    = false;
    bool _rail_on     = false;
    std::atomic<bool> _running{false};
    uint64_t _token = 0u;
};

}  // namespace lhal::v2::drivers::audio

#endif  // LHAL_V2_DRIVERS_AUDIO_ES7210_HPP_
