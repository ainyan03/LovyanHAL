// SPDX-License-Identifier: MIT
//
// Shared standalone helpers for external audio IC drivers (`drivers/audio/`).
//
// Library-separation contract:
// - Depends ONLY on `<lhal_if/v2/...>` and standard C++17 headers.
// - Never includes `<lhal/v2/hal/...>`, vendor SDKs, or RTOS headers.
// - Board-specific power rails, PA enables, delays, and mutexes are injected
//   via plain C function-pointer callbacks + `void* ctx`.
#ifndef LHAL_V2_DRIVERS_AUDIO_DETAIL_HPP_
#define LHAL_V2_DRIVERS_AUDIO_DETAIL_HPP_

#include "../../../../lhal_if/v2/audio/input.hpp"
#include "../../../../lhal_if/v2/audio/output.hpp"
#include "../../../../lhal_if/v2/bus/i2c.hpp"

#include <atomic>
#include <cstddef>
#include <cstdint>

namespace lhal::v2::drivers::audio {

/// Optional board-injected callbacks keeping drivers completely independent of
/// HAL internals, GPIO/PMIC/IO-expander implementations, and RTOS primitives.
struct AudioDriverHooks {
    lhal_if_v2_status_t (*set_rail)(void* ctx, bool on) noexcept = nullptr;
    lhal_if_v2_status_t (*set_pa)(void* ctx, bool on) noexcept   = nullptr;
    void (*delay_ms)(void* ctx, uint32_t ms) noexcept            = nullptr;
    void (*delay_us)(void* ctx, uint32_t us) noexcept            = nullptr;
    bool (*lock)(void* ctx) noexcept                             = nullptr;
    void (*unlock)(void* ctx) noexcept                           = nullptr;
    void* ctx                                                    = nullptr;
};

namespace detail {

/// Allocates a process-wide non-zero generation token using a 32-bit atomic
/// counter to avoid 64-bit libatomic dependencies on 32-bit MCUs.
inline uint64_t nextAudioDriverToken() noexcept
{
    static std::atomic<uint32_t> counter{1u};
    uint32_t v = counter.fetch_add(1u, std::memory_order_relaxed);
    if (v == 0u) {
        v = counter.fetch_add(1u, std::memory_order_relaxed);
    }
    return static_cast<uint64_t>(v);
}

constexpr lhal_if_v2_status_t normalizeBusStatus(lhal_if_v2_status_t st) noexcept
{
    return (st == LHAL_IF_V2_OK) ? LHAL_IF_V2_OK : st;
}

constexpr uint32_t kAudioExtCapMask =
    LHAL_IF_V2_AUDIO_CAP_EXT_GAIN | LHAL_IF_V2_AUDIO_CAP_EXT_POWER | LHAL_IF_V2_AUDIO_CAP_EXT_DRAIN;

constexpr bool isValidAudioFormat(const lhal_if_v2_audio_format_t* fmt) noexcept
{
    return fmt != nullptr && fmt->flags == 0u && fmt->sample_rate_hz != 0u && lhal_if_v2_audio_frame_bytes(fmt) != 0u;
}

constexpr bool isPermanentHookError(lhal_if_v2_status_t st) noexcept
{
    return st == LHAL_IF_V2_CLOSED || st == LHAL_IF_V2_UNSUPPORTED || st == LHAL_IF_V2_INVALID_ARGUMENT ||
           st == LHAL_IF_V2_NOT_CONNECTED;
}

inline void delayMs(const AudioDriverHooks& hooks, uint32_t ms) noexcept
{
    if (ms != 0u && hooks.delay_ms != nullptr) {
        hooks.delay_ms(hooks.ctx, ms);
    }
}

inline void delayUs(const AudioDriverHooks& hooks, uint32_t us) noexcept
{
    if (us != 0u && hooks.delay_us != nullptr) {
        hooks.delay_us(hooks.ctx, us);
    }
}

inline lhal_if_v2_status_t setRail(const AudioDriverHooks& hooks, bool on) noexcept
{
    if (hooks.set_rail == nullptr) {
        return LHAL_IF_V2_OK;
    }
    return hooks.set_rail(hooks.ctx, on);
}

inline lhal_if_v2_status_t setPa(const AudioDriverHooks& hooks, bool on) noexcept
{
    if (hooks.set_pa == nullptr) {
        return LHAL_IF_V2_OK;
    }
    return hooks.set_pa(hooks.ctx, on);
}

/// Optional callback-backed RAII lock guard (no-op when hooks.lock is null).
class CallbackLockGuard {
public:
    explicit CallbackLockGuard(const AudioDriverHooks& hooks) noexcept : _hooks(hooks)
    {
        if (_hooks.lock != nullptr && _hooks.unlock != nullptr) {
            _locked = _hooks.lock(_hooks.ctx);
        } else {
            _locked = true;
        }
    }

    ~CallbackLockGuard() noexcept
    {
        if (_locked && _hooks.lock != nullptr && _hooks.unlock != nullptr) {
            _hooks.unlock(_hooks.ctx);
        }
    }

    CallbackLockGuard(const CallbackLockGuard&)            = delete;
    CallbackLockGuard& operator=(const CallbackLockGuard&) = delete;

    bool locked() const noexcept
    {
        return _locked;
    }

private:
    const AudioDriverHooks& _hooks;
    bool _locked = false;
};

/// Thin register helper wrapping `lhal_if::v2::I2cDevice` with no external deps.
class I2cRegHelper {
public:
    constexpr I2cRegHelper() noexcept = default;

    lhal_if_v2_status_t begin(lhal_if::v2::I2cHandle bus, uint16_t addr, uint32_t freq_hz,
                              uint32_t lock_wait_us) noexcept
    {
        return _dev.begin(bus, addr, freq_hz, false, lock_wait_us);
    }

    bool isBound() const noexcept
    {
        return _dev.isBound();
    }

    lhal_if_v2_status_t probe() const noexcept
    {
        uint8_t dummy = 0u;
        return normalizeBusStatus(_dev.write(&dummy, 0u));
    }

    lhal_if_v2_status_t writeReg8(uint8_t reg, uint8_t value) const noexcept
    {
        const uint8_t bytes[2] = {reg, value};
        return normalizeBusStatus(_dev.write(bytes, sizeof(bytes)));
    }

    lhal_if_v2_status_t readReg8(uint8_t reg, uint8_t* out_value) const noexcept
    {
        if (out_value == nullptr) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        return normalizeBusStatus(_dev.readRegister(reg, out_value, 1u));
    }

    lhal_if_v2_status_t modifyReg8(uint8_t reg, uint8_t clear_mask, uint8_t set_mask) const noexcept
    {
        uint8_t val = 0u;
        auto st     = readReg8(reg, &val);
        if (st != LHAL_IF_V2_OK) {
            return st;
        }
        const uint8_t next = static_cast<uint8_t>((val & static_cast<uint8_t>(~clear_mask)) | set_mask);
        if (next == val) {
            return LHAL_IF_V2_OK;
        }
        return writeReg8(reg, next);
    }

    lhal_if_v2_status_t writeReg16Be(uint8_t reg, uint16_t value) const noexcept
    {
        const uint8_t bytes[3] = {reg, static_cast<uint8_t>(value >> 8), static_cast<uint8_t>(value & 0xFFu)};
        return normalizeBusStatus(_dev.write(bytes, sizeof(bytes)));
    }

    lhal_if_v2_status_t readReg16Be(uint8_t reg, uint16_t* out_value) const noexcept
    {
        if (out_value == nullptr) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        uint8_t raw[2]{};
        const auto st = normalizeBusStatus(_dev.readRegister(reg, raw, sizeof(raw)));
        if (st != LHAL_IF_V2_OK) {
            return st;
        }
        *out_value = static_cast<uint16_t>((static_cast<uint16_t>(raw[0]) << 8) | raw[1]);
        return LHAL_IF_V2_OK;
    }

    struct RegPair {
        uint8_t reg;
        uint8_t val;
    };

    lhal_if_v2_status_t writePairs(const RegPair* pairs, size_t count, const AudioDriverHooks& hooks = {},
                                   uint8_t retries = 0u) const noexcept
    {
        if (pairs == nullptr && count > 0u) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        for (size_t i = 0u; i < count; ++i) {
            lhal_if_v2_status_t st = LHAL_IF_V2_OK;
            for (uint8_t attempt = 0u;; ++attempt) {
                st = writeReg8(pairs[i].reg, pairs[i].val);
                if (st == LHAL_IF_V2_OK || attempt >= retries) {
                    break;
                }
                delayMs(hooks, 1u);
            }
            if (st != LHAL_IF_V2_OK) {
                return st;
            }
        }
        return LHAL_IF_V2_OK;
    }

private:
    lhal_if::v2::I2cDevice _dev{};
};

}  // namespace detail

}  // namespace lhal::v2::drivers::audio

#endif  // LHAL_V2_DRIVERS_AUDIO_DETAIL_HPP_
