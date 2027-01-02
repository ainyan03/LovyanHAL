// SPDX-License-Identifier: MIT
//
// Supported: AW8737A (host tests).
//
// Standalone Awinic AW8737A one-wire pulse-coded Class-D PA driver.
// Zero dependency on HAL internals or SDK headers; pin level and timing are
// supplied via plain C callbacks.
#ifndef LHAL_V2_DRIVERS_AUDIO_AW8737A_HPP_
#define LHAL_V2_DRIVERS_AUDIO_AW8737A_HPP_

#include "detail.hpp"

#include <cstdint>

namespace lhal::v2::drivers::audio {

struct Aw8737aConfig {
    /// Pulse-coded operating mode (1..4 rising edges). Mode 2 = 1 W default.
    uint8_t mode                                      = 2u;
    uint32_t off_low_ms                               = 2u;
    uint32_t pulse_us                                 = 5u;
    void (*set_pin)(void* ctx, bool high) noexcept    = nullptr;
    void (*delay_ms)(void* ctx, uint32_t ms) noexcept = nullptr;
    void (*delay_us)(void* ctx, uint32_t us) noexcept = nullptr;
    void* ctx                                         = nullptr;
};

/// Awinic AW8737A one-wire pulse-controlled amplifier enable driver.
class Aw8737a {
public:
    Aw8737a()                          = default;
    Aw8737a(const Aw8737a&)            = delete;
    Aw8737a& operator=(const Aw8737a&) = delete;
    ~Aw8737a()
    {
        end();
    }

    lhal_if_v2_status_t begin(const Aw8737aConfig& cfg) noexcept
    {
        if (cfg.set_pin == nullptr || cfg.mode < 1u || cfg.mode > 4u) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        end();
        _cfg     = cfg;
        _enabled = false;
        _cfg.set_pin(_cfg.ctx, false);
        _token = detail::nextAudioDriverToken();
        return LHAL_IF_V2_OK;
    }

    void end() noexcept
    {
        if (_token != 0u && _cfg.set_pin != nullptr) {
            _cfg.set_pin(_cfg.ctx, false);
        }
        _token   = 0u;
        _enabled = false;
        _cfg     = {};
    }

    lhal_if_v2_status_t setEnabled(bool on) noexcept
    {
        if (_token == 0u || _cfg.set_pin == nullptr) {
            return LHAL_IF_V2_CLOSED;
        }
        if (!on) {
            _cfg.set_pin(_cfg.ctx, false);
            _enabled = false;
            return LHAL_IF_V2_OK;
        }
        _cfg.set_pin(_cfg.ctx, false);
        if (_cfg.delay_ms != nullptr && _cfg.off_low_ms != 0u) {
            _cfg.delay_ms(_cfg.ctx, _cfg.off_low_ms);
        }
        for (uint8_t i = 0u; i < _cfg.mode; ++i) {
            if (i > 0u) {
                _cfg.set_pin(_cfg.ctx, false);
                if (_cfg.delay_us != nullptr && _cfg.pulse_us != 0u) {
                    _cfg.delay_us(_cfg.ctx, _cfg.pulse_us);
                }
            }
            _cfg.set_pin(_cfg.ctx, true);
            if (i + 1u < _cfg.mode && _cfg.delay_us != nullptr && _cfg.pulse_us != 0u) {
                _cfg.delay_us(_cfg.ctx, _cfg.pulse_us);
            }
        }
        _enabled = true;
        return LHAL_IF_V2_OK;
    }

    bool enabled() const noexcept
    {
        return _enabled;
    }

private:
    Aw8737aConfig _cfg{};
    bool _enabled   = false;
    uint64_t _token = 0u;
};

}  // namespace lhal::v2::drivers::audio

#endif  // LHAL_V2_DRIVERS_AUDIO_AW8737A_HPP_
