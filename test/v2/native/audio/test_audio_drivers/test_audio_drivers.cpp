// SPDX-License-Identifier: MIT
// Unit tests and library-separation compile fence for standalone audio IC
// drivers under `lhal/v2/drivers/audio/`.
//
// IMPORTANT: Keep all `drivers/audio/` includes ABOVE any `<lhal/v2/hal/...>`
// header so this TU proves the drivers compile strictly against `lhal_if/v2`.
#include <lhal/v2/drivers/audio/audio.hpp>

#if defined(LHAL_V2_HAL_AUDIO_AUDIO_HPP_) || defined(LHAL_I2S_I2S_HPP_) || defined(LHAL_V2_HAL_BUS_BUS_HPP_)
#error "drivers/audio headers must not depend on lhal/v2/hal internals"
#endif

#include <gtest/gtest.h>

#include <cstdint>
#include <cstring>
#include <map>
#include <string>
#include <utility>
#include <vector>

namespace {

using namespace lhal::v2::drivers::audio;

struct MockI2c {
    std::map<std::pair<uint16_t, uint8_t>, uint8_t> regs8;
    std::map<std::pair<uint16_t, uint8_t>, uint16_t> regs16;
    std::vector<std::tuple<uint16_t, uint8_t, uint16_t>> writes;
    uint16_t expect_addr = 0u;
    bool use_16bit_be    = false;
    bool fail_next_write = false;
    bool fail_probe      = false;

    static lhal_if_v2_status_t opTransfer(void* ctx, uint64_t token, const lhal_if_v2_i2c_target_t* target,
                                          const lhal_if_v2_i2c_msg_t* msgs, size_t count) noexcept
    {
        auto* self = static_cast<MockI2c*>(ctx);
        if (self == nullptr || token == 0u || target == nullptr || msgs == nullptr || count == 0u) {
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if (self->expect_addr != 0u && target->addr != self->expect_addr) {
            return LHAL_IF_V2_I2C_NO_ACK;
        }
        if (count == 1u && (msgs[0].flags & LHAL_IF_V2_I2C_FLAG_READ) == 0u && msgs[0].len == 0u) {
            return self->fail_probe ? LHAL_IF_V2_I2C_NO_ACK : LHAL_IF_V2_OK;
        }
        if (count == 1u && (msgs[0].flags & LHAL_IF_V2_I2C_FLAG_READ) == 0u) {
            if (self->fail_next_write) {
                self->fail_next_write = false;
                return LHAL_IF_V2_IO_ERROR;
            }
            const auto* d = msgs[0].data;
            if (msgs[0].len == 2u && !self->use_16bit_be) {
                self->regs8[{target->addr, d[0]}] = d[1];
                self->writes.emplace_back(target->addr, d[0], d[1]);
                return LHAL_IF_V2_OK;
            }
            if (msgs[0].len == 3u && self->use_16bit_be) {
                const uint16_t v = static_cast<uint16_t>((static_cast<uint16_t>(d[1]) << 8) | d[2]);
                self->regs16[{target->addr, d[0]}] = v;
                self->writes.emplace_back(target->addr, d[0], v);
                return LHAL_IF_V2_OK;
            }
            return LHAL_IF_V2_INVALID_ARGUMENT;
        }
        if (count == 2u && (msgs[0].flags & LHAL_IF_V2_I2C_FLAG_READ) == 0u && msgs[0].len == 1u &&
            (msgs[1].flags & LHAL_IF_V2_I2C_FLAG_READ) != 0u) {
            const uint8_t reg = msgs[0].data[0];
            if (msgs[1].len == 1u) {
                auto it = self->regs8.find({target->addr, reg});
                msgs[1].data[0] = (it != self->regs8.end()) ? it->second : 0u;
                return LHAL_IF_V2_OK;
            }
            if (msgs[1].len == 2u) {
                auto it = self->regs16.find({target->addr, reg});
                const uint16_t v = (it != self->regs16.end()) ? it->second : 0u;
                msgs[1].data[0] = static_cast<uint8_t>(v >> 8);
                msgs[1].data[1] = static_cast<uint8_t>(v & 0xFFu);
                return LHAL_IF_V2_OK;
            }
        }
        return LHAL_IF_V2_UNSUPPORTED;
    }

    uint8_t get8(uint16_t addr, uint8_t reg) const
    {
        auto it = regs8.find({addr, reg});
        return (it != regs8.end()) ? it->second : 0u;
    }

    uint16_t get16(uint16_t addr, uint8_t reg) const
    {
        auto it = regs16.find({addr, reg});
        return (it != regs16.end()) ? it->second : 0u;
    }

    lhal_if::v2::I2cHandle handle() noexcept
    {
        static constexpr lhal_if_v2_i2c_ops_t kOps{&MockI2c::opTransfer, nullptr};
        return lhal_if_v2_i2c_handle_t{this, &kOps, 1u};
    }
};

struct MockAudioOut {
    bool running                 = false;
    bool fail_start              = false;
    bool fail_stop_once          = false;
    uint32_t starts              = 0u;
    uint32_t stops               = 0u;
    uint32_t writes              = 0u;
    lhal_if_v2_audio_format_t df = {44100u, LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE, 2u, 0u};

    static lhal_if_v2_status_t opGetInfo(void* ctx, uint64_t, lhal_if_v2_audio_info_t* info) noexcept
    {
        auto* self           = static_cast<MockAudioOut*>(ctx);
        *info                = {};
        info->default_format = self->df;
        info->caps           = LHAL_IF_V2_AUDIO_CAP_BUFFER_LEVEL | LHAL_IF_V2_AUDIO_CAP_EXT_DRAIN;
        info->state          = self->running ? LHAL_IF_V2_AUDIO_STATE_RUNNING : LHAL_IF_V2_AUDIO_STATE_STOPPED;
        return LHAL_IF_V2_OK;
    }
    static lhal_if_v2_status_t opStart(void* ctx, uint64_t, const lhal_if_v2_audio_format_t*) noexcept
    {
        auto* self = static_cast<MockAudioOut*>(ctx);
        if (self->fail_start) return LHAL_IF_V2_IO_ERROR;
        self->running = true;
        ++self->starts;
        return LHAL_IF_V2_OK;
    }
    static lhal_if_v2_status_t opStop(void* ctx, uint64_t, uint32_t, uint8_t* out_stopped) noexcept
    {
        auto* self = static_cast<MockAudioOut*>(ctx);
        if (self->fail_stop_once) {
            self->fail_stop_once = false;
            if (out_stopped) *out_stopped = 0u;
            return LHAL_IF_V2_INVALID_STATE;
        }
        self->running = false;
        ++self->stops;
        if (out_stopped) *out_stopped = 1u;
        return LHAL_IF_V2_OK;
    }
    static lhal_if_v2_status_t opWrite(void* ctx, uint64_t, const void*, size_t n, uint32_t, size_t* out) noexcept
    {
        auto* self = static_cast<MockAudioOut*>(ctx);
        ++self->writes;
        if (out) *out = n;
        return LHAL_IF_V2_OK;
    }
    static lhal_if_v2_status_t opWritable(void*, uint64_t, size_t* out) noexcept
    {
        if (out) *out = 256u;
        return LHAL_IF_V2_OK;
    }
    static const void* opQueryExt(void*, uint64_t, uint32_t ext_id) noexcept
    {
        static const uint8_t kSentinel = 0xAAu;
        return (ext_id == LHAL_IF_V2_AUDIO_EXT_DRAIN) ? &kSentinel : nullptr;
    }

    lhal_if::v2::AudioOutHandle handle() noexcept
    {
        static constexpr lhal_if_v2_audio_out_ops_t kOps{&MockAudioOut::opGetInfo, &MockAudioOut::opStart,
                                                         &MockAudioOut::opStop, &MockAudioOut::opWrite,
                                                         &MockAudioOut::opWritable, &MockAudioOut::opQueryExt};
        return lhal_if_v2_audio_out_handle_t{this, &kOps, 1u};
    }
};

struct MockAudioIn {
    bool running                 = false;
    bool fail_start              = false;
    bool fail_stop_once          = false;
    uint32_t starts              = 0u;
    uint32_t stops               = 0u;
    uint32_t reads               = 0u;
    lhal_if_v2_audio_format_t df = {16000u, LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE, 2u, 0u};

    static lhal_if_v2_status_t opGetInfo(void* ctx, uint64_t, lhal_if_v2_audio_info_t* info) noexcept
    {
        auto* self           = static_cast<MockAudioIn*>(ctx);
        *info                = {};
        info->default_format = self->df;
        info->caps           = LHAL_IF_V2_AUDIO_CAP_BUFFER_LEVEL;
        info->state          = self->running ? LHAL_IF_V2_AUDIO_STATE_RUNNING : LHAL_IF_V2_AUDIO_STATE_STOPPED;
        return LHAL_IF_V2_OK;
    }
    static lhal_if_v2_status_t opStart(void* ctx, uint64_t, const lhal_if_v2_audio_format_t*) noexcept
    {
        auto* self = static_cast<MockAudioIn*>(ctx);
        if (self->fail_start) return LHAL_IF_V2_IO_ERROR;
        self->running = true;
        ++self->starts;
        return LHAL_IF_V2_OK;
    }
    static lhal_if_v2_status_t opStop(void* ctx, uint64_t, uint32_t, uint8_t* out_stopped) noexcept
    {
        auto* self = static_cast<MockAudioIn*>(ctx);
        if (self->fail_stop_once) {
            self->fail_stop_once = false;
            if (out_stopped) *out_stopped = 0u;
            return LHAL_IF_V2_INVALID_STATE;
        }
        self->running = false;
        ++self->stops;
        if (out_stopped) *out_stopped = 1u;
        return LHAL_IF_V2_OK;
    }
    static lhal_if_v2_status_t opRead(void* ctx, uint64_t, void*, size_t n, uint32_t, size_t* out) noexcept
    {
        auto* self = static_cast<MockAudioIn*>(ctx);
        ++self->reads;
        if (out) *out = n;
        return LHAL_IF_V2_OK;
    }
    static lhal_if_v2_status_t opReadable(void*, uint64_t, size_t* out) noexcept
    {
        if (out) *out = 128u;
        return LHAL_IF_V2_OK;
    }

    lhal_if::v2::AudioInHandle handle() noexcept
    {
        static constexpr lhal_if_v2_audio_in_ops_t kOps{&MockAudioIn::opGetInfo, &MockAudioIn::opStart,
                                                        &MockAudioIn::opStop, &MockAudioIn::opRead,
                                                        &MockAudioIn::opReadable, nullptr};
        return lhal_if_v2_audio_in_handle_t{this, &kOps, 1u};
    }
};

struct HookLog {
    std::vector<std::string> events;
    bool fail_pa_on       = false;
    bool fail_pa_off_once = false;
    static lhal_if_v2_status_t setRail(void* ctx, bool on) noexcept
    {
        static_cast<HookLog*>(ctx)->events.push_back(on ? "rail_on" : "rail_off");
        return LHAL_IF_V2_OK;
    }
    static lhal_if_v2_status_t setPa(void* ctx, bool on) noexcept
    {
        auto* self = static_cast<HookLog*>(ctx);
        self->events.push_back(on ? "pa_on" : "pa_off");
        if (!on && self->fail_pa_off_once) {
            self->fail_pa_off_once = false;
            return LHAL_IF_V2_IO_ERROR;
        }
        return (on && self->fail_pa_on) ? LHAL_IF_V2_IO_ERROR : LHAL_IF_V2_OK;
    }
    static void delayMs(void* ctx, uint32_t ms) noexcept
    {
        static_cast<HookLog*>(ctx)->events.push_back("delay_ms:" + std::to_string(ms));
    }
    static void delayUs(void* ctx, uint32_t us) noexcept
    {
        static_cast<HookLog*>(ctx)->events.push_back("delay_us:" + std::to_string(us));
    }
    static void setPin(void* ctx, bool hi) noexcept
    {
        static_cast<HookLog*>(ctx)->events.push_back(hi ? "pin_hi" : "pin_lo");
    }
};

TEST(AudioDriversTest, Aw88298IdGainMuteAndLifecycle)
{
    MockI2c i2c;
    i2c.expect_addr  = Aw88298::kDefaultAddr;
    i2c.use_16bit_be = true;
    i2c.regs16[{Aw88298::kDefaultAddr, Aw88298::kRegId}] = 0x1234u;
    MockAudioOut inner;
    Aw88298 drv;

    EXPECT_EQ(drv.begin(i2c.handle(), inner.handle()), LHAL_IF_V2_DEVICE_MISMATCH);
    i2c.regs16[{Aw88298::kDefaultAddr, Aw88298::kRegId}] = Aw88298::kChipId;

    HookLog hooks;
    Aw88298Config cfg{};
    cfg.default_gain_centi_db = -650;  // -6.5 dB => coarse 1 (-6), fine 1 (-0.5) => 0x11
    cfg.hooks.set_pa          = &HookLog::setPa;
    cfg.hooks.ctx             = &hooks;
    ASSERT_EQ(drv.begin(i2c.handle(), inner.handle(), cfg), LHAL_IF_V2_OK);

    auto h = drv.handle();
    lhal_if_v2_audio_format_t bad_rate{4000u, LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE, 2u, 0u};
    EXPECT_EQ(h.start(bad_rate), LHAL_IF_V2_UNSUPPORTED);

    lhal_if_v2_audio_format_t fmt{44100u, LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE, 2u, 0u};
    ASSERT_EQ(h.start(fmt), LHAL_IF_V2_OK);
    EXPECT_EQ(i2c.get16(Aw88298::kDefaultAddr, Aw88298::kRegHagcCfg4), 0x1164u);
    EXPECT_EQ(i2c.get16(Aw88298::kDefaultAddr, Aw88298::kRegSysCtrl), 0x4040u);

    auto* gain = h.extGain();
    ASSERT_NE(gain, nullptr);
    int16_t applied = 0;
    EXPECT_EQ(gain->set_gain(h.raw.ctx, h.raw.token, -1200, &applied), LHAL_IF_V2_OK);
    EXPECT_EQ(applied, -1200);
    EXPECT_EQ(i2c.get16(Aw88298::kDefaultAddr, Aw88298::kRegHagcCfg4), 0x2064u);
    EXPECT_EQ(gain->set_mute(h.raw.ctx, h.raw.token, 1u), LHAL_IF_V2_OK);
    EXPECT_NE(static_cast<uint16_t>(i2c.get16(Aw88298::kDefaultAddr, Aw88298::kRegSysCtrl2) & Aw88298::kSys2HmuteBit),
              0u);

    auto* pwr = h.extPower();
    ASSERT_NE(pwr, nullptr);
    EXPECT_EQ(pwr->set_power(h.raw.ctx, h.raw.token, 0u), LHAL_IF_V2_INVALID_STATE);

    bool stopped = false;
    EXPECT_EQ(h.stop(&stopped), LHAL_IF_V2_OK);
    EXPECT_TRUE(stopped);
    EXPECT_EQ(i2c.get16(Aw88298::kDefaultAddr, Aw88298::kRegSysCtrl), 0x4000u);

    // While PA/RST is OFF after stop(), gain/mute/power/sleep update cached
    // state without touching I2C, and updated gain/mute apply on next start().
    i2c.fail_next_write = true;
    EXPECT_EQ(gain->set_gain(h.raw.ctx, h.raw.token, -600, &applied), LHAL_IF_V2_OK);
    EXPECT_EQ(applied, -600);
    EXPECT_EQ(gain->set_mute(h.raw.ctx, h.raw.token, 0u), LHAL_IF_V2_OK);
    EXPECT_EQ(pwr->set_power(h.raw.ctx, h.raw.token, 0u), LHAL_IF_V2_OK);
    EXPECT_EQ(pwr->set_power(h.raw.ctx, h.raw.token, 1u), LHAL_IF_V2_OK);
    EXPECT_EQ(pwr->set_sleep(h.raw.ctx, h.raw.token, 1u), LHAL_IF_V2_OK);
    EXPECT_EQ(pwr->set_sleep(h.raw.ctx, h.raw.token, 0u), LHAL_IF_V2_OK);
    EXPECT_TRUE(i2c.fail_next_write);
    i2c.fail_next_write = false;
    ASSERT_EQ(h.start(fmt), LHAL_IF_V2_OK);
    EXPECT_EQ(i2c.get16(Aw88298::kDefaultAddr, Aw88298::kRegHagcCfg4), 0x1064u);
    EXPECT_EQ(static_cast<uint16_t>(i2c.get16(Aw88298::kDefaultAddr, Aw88298::kRegSysCtrl2) & Aw88298::kSys2HmuteBit),
              0u);
    ASSERT_EQ(h.stop(&stopped), LHAL_IF_V2_OK);
    drv.end();
}

TEST(AudioDriversTest, Es8311FullDuplexClockIsolationAndCaptureArm)
{
    MockI2c i2c;
    i2c.expect_addr = Es8311::kDefaultAddr0;
    i2c.regs8[{Es8311::kDefaultAddr0, Es8311::kRegChipId1}] = 0x83u;
    i2c.regs8[{Es8311::kDefaultAddr0, Es8311::kRegChipId2}] = 0x11u;
    MockAudioOut out_inner;
    MockAudioIn in_inner;
    HookLog hooks;

    Es8311Config cfg{};
    cfg.default_dac_centi_db   = 600;
    cfg.default_adc_centi_db   = 600;
    cfg.adc_pga_gain_code      = 7u;
    cfg.post_clock_capture_arm = true;
    cfg.keep_rail_powered      = true;
    cfg.hooks.set_rail         = &HookLog::setRail;
    cfg.hooks.set_pa           = &HookLog::setPa;
    cfg.hooks.delay_ms         = &HookLog::delayMs;
    cfg.hooks.ctx              = &hooks;

    Es8311 codec;
    ASSERT_EQ(codec.begin(i2c.handle(), out_inner.handle(), in_inner.handle(), cfg), LHAL_IF_V2_OK);
    auto out_h = codec.audioOutHandle();
    auto in_h  = codec.audioInHandle();

    lhal_if_v2_audio_format_t fmt{16000u, LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE, 1u, 0u};
    ASSERT_EQ(out_h.start(fmt), LHAL_IF_V2_OK);
    EXPECT_EQ(i2c.get8(Es8311::kDefaultAddr0, Es8311::kRegClkMgr01), 0xB5u);
    EXPECT_EQ(i2c.get8(Es8311::kDefaultAddr0, Es8311::kRegDacVol32), 0xCBu);

    ASSERT_EQ(in_h.start(fmt), LHAL_IF_V2_OK);
    EXPECT_EQ(i2c.get8(Es8311::kDefaultAddr0, Es8311::kRegClkMgr01), 0xBFu);
    EXPECT_EQ(i2c.get8(Es8311::kDefaultAddr0, Es8311::kRegAdcPga14), 0x17u);

    auto* out_pwr = out_h.extPower();
    ASSERT_NE(out_pwr, nullptr);
    EXPECT_EQ(out_pwr->set_power(out_h.raw.ctx, out_h.raw.token, 0u), LHAL_IF_V2_INVALID_STATE);

    bool stopped = false;
    ASSERT_EQ(out_h.stop(&stopped), LHAL_IF_V2_OK);
    EXPECT_TRUE(stopped);
    // Capture still active => keep ADC clock bit active.
    EXPECT_EQ(i2c.get8(Es8311::kDefaultAddr0, Es8311::kRegClkMgr01), 0xBAu);
    EXPECT_TRUE(in_inner.running);

    // Mute ADC stores 0x00 and restores stored gain on unmute.
    auto* in_gain = in_h.extGain();
    ASSERT_NE(in_gain, nullptr);
    EXPECT_EQ(in_gain->set_mute(in_h.raw.ctx, in_h.raw.token, 1u), LHAL_IF_V2_OK);
    EXPECT_EQ(i2c.get8(Es8311::kDefaultAddr0, Es8311::kRegAdcVol17), 0x00u);
    EXPECT_EQ(in_gain->set_mute(in_h.raw.ctx, in_h.raw.token, 0u), LHAL_IF_V2_OK);
    EXPECT_EQ(i2c.get8(Es8311::kDefaultAddr0, Es8311::kRegAdcVol17), 0xCBu);

    ASSERT_EQ(in_h.stop(&stopped), LHAL_IF_V2_OK);
    EXPECT_TRUE(stopped);
    codec.end();
}

TEST(AudioDriversTest, Es7210NonUniformGainTableAndMicMask)
{
    MockI2c i2c;
    i2c.expect_addr = Es7210::kDefaultAddr;
    i2c.regs8[{Es7210::kDefaultAddr, Es7210::kRegChipId1}] = 0x72u;
    i2c.regs8[{Es7210::kDefaultAddr, Es7210::kRegChipId0}] = 0x10u;
    MockAudioIn inner;
    Es7210 adc;
    Es7210Config cfg{};
    cfg.mic_mask = 0x03u;
    ASSERT_EQ(adc.begin(i2c.handle(), inner.handle(), cfg), LHAL_IF_V2_OK);

    auto h = adc.handle();
    lhal_if_v2_audio_format_t fmt{16000u, LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE, 2u, 0u};
    ASSERT_EQ(h.start(fmt), LHAL_IF_V2_OK);
    EXPECT_EQ(i2c.get8(Es7210::kDefaultAddr, Es7210::kRegMic12Pdn), 0x00u);
    EXPECT_EQ(i2c.get8(Es7210::kDefaultAddr, Es7210::kRegMic34Pdn), 0xFFu);
    EXPECT_EQ(i2c.get8(Es7210::kDefaultAddr, 0x12u), 0x00u);

    auto* gain = h.extGain();
    ASSERT_NE(gain, nullptr);
    int16_t applied = 0;
    EXPECT_EQ(gain->set_gain(h.raw.ctx, h.raw.token, 3450, &applied), LHAL_IF_V2_OK);
    EXPECT_EQ(applied, 3450);
    EXPECT_EQ(i2c.get8(Es7210::kDefaultAddr, Es7210::kRegMic1Gain), 0x1Cu);
    EXPECT_EQ(i2c.get8(Es7210::kDefaultAddr, Es7210::kRegMic1Gain + 1u), 0x1Cu);
    EXPECT_EQ(i2c.get8(Es7210::kDefaultAddr, Es7210::kRegMic1Gain + 2u), 0x00u);

    EXPECT_EQ(gain->set_mute(h.raw.ctx, h.raw.token, 1u), LHAL_IF_V2_OK);
    EXPECT_EQ(i2c.get8(Es7210::kDefaultAddr, Es7210::kRegAdc12Mute), 0x03u);

    bool stopped = false;
    EXPECT_EQ(h.stop(&stopped), LHAL_IF_V2_OK);
    EXPECT_EQ(i2c.get8(Es7210::kDefaultAddr, Es7210::kRegMic12Pdn), 0xFFu);
    adc.end();

    cfg.tdm_mode = true;
    ASSERT_EQ(adc.begin(i2c.handle(), inner.handle(), cfg), LHAL_IF_V2_OK);
    ASSERT_EQ(adc.handle().start(fmt), LHAL_IF_V2_OK);
    EXPECT_EQ(i2c.get8(Es7210::kDefaultAddr, 0x12u), 0x02u);
    adc.end();
}

TEST(AudioDriversTest, Es8388ClickFreeStopAndRollback)
{
    MockI2c i2c;
    i2c.expect_addr = Es8388::kDefaultAddr0;
    MockAudioOut out_inner;
    HookLog hooks;
    hooks.fail_pa_on = true;

    Es8388Config cfg{};
    cfg.hooks.set_pa   = &HookLog::setPa;
    cfg.hooks.delay_ms = &HookLog::delayMs;
    cfg.hooks.ctx      = &hooks;

    Es8388 codec;
    ASSERT_EQ(codec.begin(i2c.handle(), out_inner.handle(), {}, cfg), LHAL_IF_V2_OK);
    auto h = codec.audioOutHandle();
    lhal_if_v2_audio_format_t fmt{44100u, LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE, 2u, 0u};
    EXPECT_EQ(h.start(fmt), LHAL_IF_V2_IO_ERROR);
    EXPECT_FALSE(out_inner.running);
    EXPECT_EQ(i2c.get8(Es8388::kDefaultAddr0, Es8388::kRegDacPower), 0xC0u);

    hooks.fail_pa_on = false;
    ASSERT_EQ(h.start(fmt), LHAL_IF_V2_OK);
    bool stopped = false;
    ASSERT_EQ(h.stop(&stopped), LHAL_IF_V2_OK);
    EXPECT_TRUE(stopped);
    EXPECT_EQ(i2c.get8(Es8388::kDefaultAddr0, Es8388::kRegDacCtrl3), 0x24u);
    EXPECT_EQ(i2c.get8(Es8388::kDefaultAddr0, Es8388::kRegDacPower), 0xC0u);
    EXPECT_EQ(i2c.get8(Es8388::kDefaultAddr0, Es8388::kRegChipPower), 0xFFu);
    codec.end();
}

TEST(AudioDriversTest, Aw8737aOneWirePulseCount)
{
    HookLog log;
    Aw8737a pa;
    Aw8737aConfig cfg{};
    cfg.mode     = 2u;
    cfg.set_pin  = &HookLog::setPin;
    cfg.delay_ms = &HookLog::delayMs;
    cfg.delay_us = &HookLog::delayUs;
    cfg.ctx      = &log;
    ASSERT_EQ(pa.begin(cfg), LHAL_IF_V2_OK);
    log.events.clear();
    ASSERT_EQ(pa.setEnabled(true), LHAL_IF_V2_OK);
    int hi_edges = 0;
    for (const auto& e : log.events) {
        if (e == "pin_hi") ++hi_edges;
    }
    EXPECT_EQ(hi_edges, 2);
    EXPECT_TRUE(pa.enabled());
    ASSERT_EQ(pa.setEnabled(false), LHAL_IF_V2_OK);
    EXPECT_FALSE(pa.enabled());
    pa.end();
}

TEST(AudioDriversTest, R1ReviewRegressionsContractsAndLifecycle)
{
    // 1. Aw88298: getInfo null check, unknown ext blocked, invalid rate=0,
    //    inner_stopped==false preserves running, power(1)/sleep(0) preserve I2SEN.
    {
        MockI2c i2c;
        i2c.expect_addr                                       = Aw88298::kDefaultAddr;
        i2c.use_16bit_be                                      = true;
        i2c.regs16[{Aw88298::kDefaultAddr, Aw88298::kRegId}] = Aw88298::kChipId;
        MockAudioOut inner;
        HookLog hooks;
        Aw88298 drv;
        Aw88298Config cfg{};
        cfg.hooks.set_pa = &HookLog::setPa;
        cfg.hooks.ctx    = &hooks;
        ASSERT_EQ(drv.begin(i2c.handle(), inner.handle(), cfg), LHAL_IF_V2_OK);
        auto h = drv.handle();
        EXPECT_EQ(h.raw.ops->get_info(h.raw.ctx, h.raw.token, nullptr), LHAL_IF_V2_INVALID_ARGUMENT);
        lhal_if_v2_audio_info_t info{};
        ASSERT_EQ(h.getInfo(info), LHAL_IF_V2_OK);
        EXPECT_EQ(static_cast<uint32_t>(info.caps & LHAL_IF_V2_AUDIO_CAP_EXT_DRAIN), 0u);
        EXPECT_EQ(h.queryExt(LHAL_IF_V2_AUDIO_EXT_DRAIN), nullptr);

        lhal_if_v2_audio_format_t zero_rate{0u, LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE, 2u, 0u};
        EXPECT_EQ(h.start(zero_rate), LHAL_IF_V2_INVALID_ARGUMENT);

        lhal_if_v2_audio_format_t fmt{16000u, LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE, 2u, 0u};
        ASSERT_EQ(h.start(fmt), LHAL_IF_V2_OK);
        auto* pwr = h.extPower();
        ASSERT_NE(pwr, nullptr);
        EXPECT_EQ(pwr->set_power(h.raw.ctx, h.raw.token, 1u), LHAL_IF_V2_OK);
        EXPECT_EQ(pwr->set_sleep(h.raw.ctx, h.raw.token, 0u), LHAL_IF_V2_OK);
        EXPECT_EQ(i2c.get16(Aw88298::kDefaultAddr, Aw88298::kRegSysCtrl), 0x4040u);

        inner.fail_stop_once = true;
        i2c.writes.clear();
        bool stopped         = true;
        EXPECT_EQ(h.stop(&stopped), LHAL_IF_V2_INVALID_STATE);
        EXPECT_FALSE(stopped);
        bool saw_i2sctrl = false;
        bool saw_hagc    = false;
        for (const auto& w : i2c.writes) {
            if (std::get<1>(w) == Aw88298::kRegI2sCtrl) saw_i2sctrl = true;
            if (std::get<1>(w) == Aw88298::kRegHagcCfg4) saw_hagc = true;
        }
        EXPECT_TRUE(saw_i2sctrl);
        EXPECT_TRUE(saw_hagc);

        // Transient PA OFF failure must block write() until retry stop() succeeds.
        hooks.fail_pa_off_once = true;
        EXPECT_EQ(h.stop(&stopped), LHAL_IF_V2_IO_ERROR);
        EXPECT_FALSE(stopped);
        const int16_t zero_pcm[4]{};
        size_t sent = 0u;
        EXPECT_EQ(h.write(zero_pcm, 2u, 1000u, &sent), LHAL_IF_V2_INVALID_STATE);
        ASSERT_EQ(h.stop(&stopped), LHAL_IF_V2_OK);
        EXPECT_TRUE(stopped);
        drv.end();
    }

    // 2. Es8311: SDP 0x09/0x0A = 0x0C for MclkFromBclk, 2nd capture re-arms
    //    with keep_rail_powered=true, inner_stopped==false preserves running.
    {
        MockI2c i2c;
        i2c.expect_addr                                          = Es8311::kDefaultAddr0;
        i2c.regs8[{Es8311::kDefaultAddr0, Es8311::kRegChipId1}] = 0x83u;
        i2c.regs8[{Es8311::kDefaultAddr0, Es8311::kRegChipId2}] = 0x11u;
        MockAudioOut out_inner;
        MockAudioIn in_inner;
        HookLog hooks;
        Es8311Config cfg{};
        cfg.clock_source           = Es8311ClockSource::MclkFromBclk;
        cfg.keep_rail_powered      = true;
        cfg.post_clock_capture_arm = true;
        cfg.hooks.set_rail         = &HookLog::setRail;
        cfg.hooks.set_pa           = &HookLog::setPa;
        cfg.hooks.delay_ms         = &HookLog::delayMs;
        cfg.hooks.ctx              = &hooks;

        Es8311 codec;
        ASSERT_EQ(codec.begin(i2c.handle(), out_inner.handle(), in_inner.handle(), cfg), LHAL_IF_V2_OK);
        auto oh = codec.audioOutHandle();
        auto ih = codec.audioInHandle();
        lhal_if_v2_audio_format_t fmt{16000u, LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE, 1u, 0u};
        ASSERT_EQ(oh.start(fmt), LHAL_IF_V2_OK);
        EXPECT_EQ(i2c.get8(Es8311::kDefaultAddr0, Es8311::kRegSdpIn09), 0x0Cu);
        ASSERT_EQ(ih.start(fmt), LHAL_IF_V2_OK);
        EXPECT_EQ(i2c.get8(Es8311::kDefaultAddr0, Es8311::kRegSdpOut0A), 0x0Cu);

        // Wrong-task/failed stop preserves running state.
        in_inner.fail_stop_once = true;
        bool stopped            = true;
        EXPECT_EQ(ih.stop(&stopped), LHAL_IF_V2_INVALID_STATE);
        EXPECT_FALSE(stopped);
        ASSERT_EQ(ih.stop(&stopped), LHAL_IF_V2_OK);
        EXPECT_TRUE(stopped);

        // Second capture MUST re-issue post-clock 0x0D=0x01 arm sequence (3x).
        i2c.writes.clear();
        ASSERT_EQ(ih.start(fmt), LHAL_IF_V2_OK);
        int arm_writes = 0;
        for (const auto& w : i2c.writes) {
            if (std::get<1>(w) == Es8311::kRegSys0D && std::get<2>(w) == 0x01u) ++arm_writes;
        }
        EXPECT_GE(arm_writes, 4);  // 1 in init + 3 post-clock arm
        ASSERT_EQ(ih.stop(&stopped), LHAL_IF_V2_OK);
        ASSERT_EQ(oh.stop(&stopped), LHAL_IF_V2_OK);
        codec.end();
    }

    // 3. Es8388: full-duplex DAC start skips SCPReset (0x00=0x80), ADC-only wakes 0x00/0x01.
    {
        MockI2c i2c;
        i2c.expect_addr = Es8388::kDefaultAddr0;
        MockAudioOut out_inner;
        MockAudioIn in_inner;
        Es8388 codec;
        ASSERT_EQ(codec.begin(i2c.handle(), out_inner.handle(), in_inner.handle(), {}), LHAL_IF_V2_OK);
        auto oh = codec.audioOutHandle();
        auto ih = codec.audioInHandle();
        lhal_if_v2_audio_format_t fmt{16000u, LHAL_IF_V2_AUDIO_SAMPLE_FMT_S16_LE, 2u, 0u};

        i2c.writes.clear();
        ASSERT_EQ(ih.start(fmt), LHAL_IF_V2_OK);
        EXPECT_EQ(i2c.get8(Es8388::kDefaultAddr0, Es8388::kRegChipCtrl1), 0x0Eu);
        EXPECT_EQ(i2c.get8(Es8388::kDefaultAddr0, Es8388::kRegChipCtrl2), 0x00u);

        i2c.writes.clear();
        ASSERT_EQ(oh.start(fmt), LHAL_IF_V2_OK);
        bool saw_scpreset = false;
        for (const auto& w : i2c.writes) {
            if (std::get<1>(w) == Es8388::kRegChipCtrl1 && std::get<2>(w) == 0x80u) saw_scpreset = true;
        }
        EXPECT_FALSE(saw_scpreset);
        bool stopped = false;
        ASSERT_EQ(oh.stop(&stopped), LHAL_IF_V2_OK);
        ASSERT_EQ(ih.stop(&stopped), LHAL_IF_V2_OK);
        codec.end();
    }

    // 4. Aw8737a: re-begin with new ctx turns off old ctx pin first.
    {
        HookLog log_a, log_b;
        Aw8737a pa;
        Aw8737aConfig cfg_a{2u, 0u, 0u, &HookLog::setPin, nullptr, nullptr, &log_a};
        Aw8737aConfig cfg_b{2u, 0u, 0u, &HookLog::setPin, nullptr, nullptr, &log_b};
        ASSERT_EQ(pa.begin(cfg_a), LHAL_IF_V2_OK);
        ASSERT_EQ(pa.setEnabled(true), LHAL_IF_V2_OK);
        log_a.events.clear();
        ASSERT_EQ(pa.begin(cfg_b), LHAL_IF_V2_OK);
        ASSERT_FALSE(log_a.events.empty());
        EXPECT_EQ(log_a.events.front(), "pin_lo");
        pa.end();
    }
}

}  // namespace

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
