// SPDX-License-Identifier: MIT
// Native fake test for EspLcdDisplay (command-mode + RGB/DPI direct-FB mode).
#include <gtest/gtest.h>
#include <lhal/v2/variants/frameworks/espidf/hal/display/esp_lcd_display.hpp>

#include <array>
#include <cstdint>
#include <cstring>
#include <vector>

struct esp_lcd_panel_t {
    uint16_t width  = 8u;
    uint16_t height = 4u;
    std::vector<uint8_t> vram;
    int draw_calls   = 0;
    bool swap_xy     = false;
    bool mirror_x    = false;
    bool mirror_y    = false;
    bool disp_on     = true;
    bool sleep_mode  = false;
    bool fail_mirror = false;
};

extern "C" {

esp_err_t esp_lcd_panel_draw_bitmap(esp_lcd_panel_handle_t panel, int x_start, int y_start, int x_end, int y_end,
                                    const void* color_data)
{
    if (!panel || !color_data || x_end <= x_start || y_end <= y_start) {
        return ESP_ERR_INVALID_ARG;
    }
    ++panel->draw_calls;
    const int w          = x_end - x_start;
    const int h          = y_end - y_start;
    const auto* src      = static_cast<const uint8_t*>(color_data);
    const size_t row_len = static_cast<size_t>(w) * 2u;
    for (int y = 0; y < h; ++y) {
        uint8_t* dst = panel->vram.data() + (static_cast<size_t>(y_start + y) * panel->width + x_start) * 2u;
        std::memcpy(dst, src + static_cast<size_t>(y) * row_len, row_len);
    }
    return ESP_OK;
}

esp_err_t esp_lcd_panel_swap_xy(esp_lcd_panel_handle_t panel, bool swap_axes)
{
    panel->swap_xy = swap_axes;
    return ESP_OK;
}

esp_err_t esp_lcd_panel_mirror(esp_lcd_panel_handle_t panel, bool mirror_x, bool mirror_y)
{
    if (panel->fail_mirror) {
        return ESP_ERR_NOT_SUPPORTED;
    }
    panel->mirror_x = mirror_x;
    panel->mirror_y = mirror_y;
    return ESP_OK;
}

esp_err_t esp_lcd_panel_disp_on_off(esp_lcd_panel_handle_t panel, bool on_off)
{
    panel->disp_on = on_off;
    return ESP_OK;
}

esp_err_t esp_lcd_panel_disp_sleep(esp_lcd_panel_handle_t panel, bool sleep)
{
    panel->sleep_mode = sleep;
    return ESP_OK;
}

}  // extern "C"

using lhal::v2::variants::frameworks::espidf::display::EspLcdDisplay;
using lhal::v2::variants::frameworks::espidf::display::EspLcdDisplayConfig;
using lhal_if::v2::DisplayHandle;
using lhal_if::v2::ImageConstView;
using lhal_if::v2::ImageView;

TEST(EspLcdDisplayTest, CommandModePackedStridedFillAsyncAndExtensions)
{
    esp_lcd_panel_t fake_panel;
    fake_panel.width  = 8u;
    fake_panel.height = 4u;
    fake_panel.vram.assign(8u * 4u * 2u, 0u);

    struct WaitCtx {
        int waits           = 0;
        uint16_t brightness = 0u;
    } wctx;

    std::array<uint8_t, 64> stage{};
    EspLcdDisplayConfig cfg;
    cfg.panel             = &fake_panel;
    cfg.width             = 8u;
    cfg.height            = 4u;
    cfg.native_format     = lhal_if_v2_pixel_format_rgb565_be();
    cfg.staging_buf       = stage.data();
    cfg.staging_buf_bytes = stage.size();
    cfg.wait_done_cb      = [](void* c, uint32_t) -> lhal_if_v2_status_t {
        ++static_cast<WaitCtx*>(c)->waits;
        return LHAL_IF_V2_OK;
    };
    cfg.set_brightness_cb = [](void* c, uint16_t lvl) -> lhal_if_v2_status_t {
        static_cast<WaitCtx*>(c)->brightness = lvl;
        return LHAL_IF_V2_OK;
    };
    cfg.user_ctx = &wctx;

    EspLcdDisplay disp;
    ASSERT_EQ(disp.begin(cfg), LHAL_IF_V2_OK);
    DisplayHandle h = disp.handle();
    ASSERT_TRUE(h.valid());

    // Command mode: read_rect & EXT_DIRECT_FB unsupported
    std::array<uint8_t, 8> rbuf{};
    ImageView rview(rbuf.data(), lhal_if_v2_pixel_format_rgb565_be(), 2u, 2u);
    EXPECT_EQ(h.readRect(0u, 0u, rview), LHAL_IF_V2_UNSUPPORTED);
    EXPECT_EQ(h.extDirectFb(), nullptr);

    // Fill 8x4 with RGB565_BE red [0xF8, 0x00] -> raw_color = 0x00F8
    ASSERT_EQ(h.fillRect({0u, 0u, 8u, 4u}, 0x00F8u), LHAL_IF_V2_OK);
    EXPECT_EQ(fake_panel.vram[0], 0xF8u);
    EXPECT_EQ(fake_panel.vram[1], 0x00u);

    // Tightly packed async write -> deferred wait until flush()
    const int waits_before              = wctx.waits;
    std::array<uint8_t, 2 * 2 * 2> tile = {0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88};
    ImageConstView tile_view(tile.data(), lhal_if_v2_pixel_format_rgb565_be(), 2u, 2u);
    ASSERT_EQ(h.writeRect(1u, 1u, tile_view, LHAL_IF_V2_DISPLAY_FLAG_ASYNC), LHAL_IF_V2_OK);
    EXPECT_EQ(wctx.waits, waits_before);
    ASSERT_EQ(h.flush(), LHAL_IF_V2_OK);
    EXPECT_EQ(wctx.waits, waits_before + 1);
    EXPECT_EQ(fake_panel.vram[(1u * 8u + 1u) * 2u], 0x11u);
    EXPECT_EQ(fake_panel.vram[(2u * 8u + 2u) * 2u + 1u], 0x88u);

    // Strided sub-view write (packs via staging buffer)
    std::array<uint8_t, 4 * 2 * 2> big{};
    big[(0u * 4u + 1u) * 2u]     = 0xAAu;
    big[(0u * 4u + 1u) * 2u + 1] = 0xBBu;
    ImageConstView big_root(big.data(), lhal_if_v2_pixel_format_rgb565_be(), 4u, 2u);
    ASSERT_EQ(h.writeRect(4u, 0u, big_root.subView(1u, 0u, 1u, 1u)), LHAL_IF_V2_OK);
    EXPECT_EQ(fake_panel.vram[4u * 2u], 0xAAu);
    EXPECT_EQ(fake_panel.vram[4u * 2u + 1u], 0xBBu);

    // EXT_TRANSFORM + rollback on mirror failure
    const auto* tx = h.extTransform();
    ASSERT_NE(tx, nullptr);
    ASSERT_EQ(tx->set_transform(h.raw.ctx, h.raw.token,
                                LHAL_IF_V2_DISPLAY_TRANSFORM_SWAP_XY | LHAL_IF_V2_DISPLAY_TRANSFORM_MIRROR_X),
              LHAL_IF_V2_OK);
    lhal_if_v2_display_info_t info{};
    ASSERT_EQ(h.getInfo(info), LHAL_IF_V2_OK);
    EXPECT_EQ(info.width, 4u);
    EXPECT_EQ(info.height, 8u);

    fake_panel.fail_mirror = true;
    EXPECT_EQ(tx->set_transform(h.raw.ctx, h.raw.token, LHAL_IF_V2_DISPLAY_TRANSFORM_NONE), LHAL_IF_V2_UNSUPPORTED);
    EXPECT_TRUE(fake_panel.swap_xy);  // Rolled back cleanly

    // EXT_POWER
    const auto* pwr = h.extPower();
    ASSERT_NE(pwr, nullptr);
    ASSERT_EQ(pwr->set_power(h.raw.ctx, h.raw.token, 0u), LHAL_IF_V2_OK);
    EXPECT_FALSE(fake_panel.disp_on);
    ASSERT_EQ(pwr->set_sleep(h.raw.ctx, h.raw.token, 1u), LHAL_IF_V2_OK);
    EXPECT_TRUE(fake_panel.sleep_mode);
    ASSERT_EQ(pwr->set_brightness(h.raw.ctx, h.raw.token, 32768u), LHAL_IF_V2_OK);
    EXPECT_EQ(wctx.brightness, 32768u);
}

TEST(EspLcdDisplayTest, DirectFbModeForRgbDpiPanels)
{
    esp_lcd_panel_t fake_panel;
    std::array<uint8_t, 4 * 4 * 2> rgb_fb{};
    int present_calls = 0;

    EspLcdDisplayConfig cfg;
    cfg.panel         = &fake_panel;
    cfg.width         = 4u;
    cfg.height        = 4u;
    cfg.native_format = lhal_if_v2_pixel_format_rgb565_le();
    cfg.direct_fb     = rgb_fb.data();
    cfg.present_cb    = [](void* c, const lhal_if_v2_image_rect_t*, uint32_t) -> lhal_if_v2_status_t {
        ++(*static_cast<int*>(c));
        return LHAL_IF_V2_OK;
    };
    cfg.user_ctx = &present_calls;

    EspLcdDisplay disp;
    ASSERT_EQ(disp.begin(cfg), LHAL_IF_V2_OK);
    DisplayHandle h = disp.handle();

    const auto* dfb = h.extDirectFb();
    ASSERT_NE(dfb, nullptr);
    lhal_if_v2_image_view_t view{};
    ASSERT_EQ(dfb->lock_fb(h.raw.ctx, h.raw.token, &view, 0u), LHAL_IF_V2_OK);
    static_cast<uint8_t*>(view.data)[0] = 0x34u;
    static_cast<uint8_t*>(view.data)[1] = 0x12u;
    ASSERT_EQ(dfb->unlock_fb(h.raw.ctx, h.raw.token, nullptr), LHAL_IF_V2_OK);
    ASSERT_EQ(h.flush(), LHAL_IF_V2_OK);
    EXPECT_EQ(present_calls, 1);

    std::array<uint8_t, 2> px{};
    ImageView rview(px.data(), lhal_if_v2_pixel_format_rgb565_le(), 1u, 1u);
    ASSERT_EQ(h.readRect(0u, 0u, rview), LHAL_IF_V2_OK);
    EXPECT_EQ(px[0], 0x34u);
    EXPECT_EQ(px[1], 0x12u);
}

TEST(EspLcdDisplayTest, AllocatorTempStagingAndHorizontalTileFallback)
{
    // 1) lhal::v2::memory::Allocator temp borrow & immediate release
    {
        esp_lcd_panel_t fake_panel;
        fake_panel.width  = 320u;
        fake_panel.height = 4u;
        fake_panel.vram.assign(320u * 4u * 2u, 0u);

        lhal::v2::memory::Allocator alloc;
        EspLcdDisplayConfig cfg;
        cfg.panel         = &fake_panel;
        cfg.width         = 320u;
        cfg.height        = 4u;
        cfg.native_format = lhal_if_v2_pixel_format_rgb565_be();
        cfg.allocator     = &alloc;

        EspLcdDisplay disp;
        ASSERT_EQ(disp.begin(cfg), LHAL_IF_V2_OK);
        DisplayHandle h = disp.handle();
        ASSERT_EQ(h.fillRect({0u, 0u, 320u, 4u}, 0x00F8u), LHAL_IF_V2_OK);
        EXPECT_EQ(fake_panel.vram[0], 0xF8u);
        EXPECT_EQ(fake_panel.vram[320u * 4u * 2u - 2u], 0xF8u);
        EXPECT_EQ(fake_panel.vram[320u * 4u * 2u - 1u], 0x00u);
    }

    // 2) No staging_buf and no allocator: horizontal tile fallback on 320px wide row (> 256B stack)
    {
        esp_lcd_panel_t fake_panel;
        fake_panel.width  = 320u;
        fake_panel.height = 2u;
        fake_panel.vram.assign(320u * 2u * 2u, 0u);

        EspLcdDisplayConfig cfg;
        cfg.panel         = &fake_panel;
        cfg.width         = 320u;
        cfg.height        = 2u;
        cfg.native_format = lhal_if_v2_pixel_format_rgb565_be();

        EspLcdDisplay disp;
        ASSERT_EQ(disp.begin(cfg), LHAL_IF_V2_OK);
        DisplayHandle h = disp.handle();
        ASSERT_EQ(h.fillRect({0u, 0u, 320u, 2u}, 0x1F00u), LHAL_IF_V2_OK);
        EXPECT_EQ(fake_panel.vram[0], 0x00u);
        EXPECT_EQ(fake_panel.vram[1], 0x1Fu);
        EXPECT_EQ(fake_panel.vram[320u * 2u * 2u - 2u], 0x00u);
        EXPECT_EQ(fake_panel.vram[320u * 2u * 2u - 1u], 0x1Fu);

        // Strided write_rect wider than 256B stack buffer
        std::vector<uint8_t> wide_src(324u * 2u * 2u, 0x5Au);
        ImageConstView root(wide_src.data(), lhal_if_v2_pixel_format_rgb565_be(), 324u, 2u);
        ASSERT_EQ(h.writeRect(0u, 0u, root.subView(2u, 0u, 320u, 2u)), LHAL_IF_V2_OK);
        EXPECT_EQ(fake_panel.vram[0], 0x5Au);
        EXPECT_EQ(fake_panel.vram[320u * 2u * 2u - 1u], 0x5Au);
    }
}

int main(int argc, char** argv)
{
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
