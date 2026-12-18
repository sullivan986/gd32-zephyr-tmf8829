/*
 * SPDX-License-Identifier: Apache-2.0
 *
 * GD32VW553-IOT-V2 TMF8829 depth viewer.
 *
 * The TMF8829 ToF sensor and the fp-133hsc01g ST7789 240x240 LCD share
 * SPI0. Each device has its own chip select in cs-gpios; the Zephyr SPI
 * context lock serialises transfers and reconfigures the bus clock/mode
 * when the active device changes.
 *
 * The 48x32 depth map is painted directly into a 240x240 RGB565 frame
 * buffer and pushed to the panel once per measurement.
 */

#include <string.h>

#include <zephyr/device.h>
#include <zephyr/drivers/display.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>

#include "tmf8829.h"

#define PIXELS TMF8829_MAX_CELLS
#define FRAME_TIMEOUT_MS 3000

#define LCD_WIDTH 240
#define LCD_HEIGHT 240

#define RGB565(r, g, b) ((uint16_t)((((r) & 0x1FU) << 11) | (((g) & 0x3FU) << 5) | ((b) & 0x1FU)))
#define COLOR_BLACK RGB565(0, 0, 0)
#define COLOR_WHITE RGB565(31, 63, 31)
#define COLOR_RED RGB565(31, 0, 0)
#define COLOR_GREEN RGB565(0, 63, 0)
#define COLOR_BLUE RGB565(0, 0, 31)

static const struct gpio_dt_spec led = GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);
static const struct device *const display = DEVICE_DT_GET(DT_CHOSEN(zephyr_display));

static Tmf8829 sensor;
static uint16_t depth[PIXELS];
static uint8_t framebuffer[LCD_WIDTH * LCD_HEIGHT * 2U];

static int lcd_write_frame(void)
{
    struct display_buffer_descriptor desc = {
        .buf_size = sizeof(framebuffer),
        .width = LCD_WIDTH,
        .height = LCD_HEIGHT,
        .pitch = LCD_WIDTH,
    };

    return display_write(display, 0U, 0U, &desc, framebuffer);
}

static inline void fb_set_pixel(uint16_t x, uint16_t y, uint16_t color)
{
    const size_t index = ((size_t)y * LCD_WIDTH + x) * 2U;

    framebuffer[index] = (uint8_t)(color >> 8);
    framebuffer[index + 1U] = (uint8_t)(color & 0xFFU);
}

static void fb_fill_block(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t color)
{
    for (uint16_t row = 0U; row < h; row++)
    {
        for (uint16_t col = 0U; col < w; col++)
        {
            fb_set_pixel((uint16_t)(x + col), (uint16_t)(y + row), color);
        }
    }
}

/*
 * Distance to RGB565: near objects red, then yellow and green, far objects
 * blue. Missing targets and the out-of-range sentinel stay black.
 */
static uint16_t depth_color(uint16_t mm)
{
    if ((mm == TMF8829_DEPTH_INVALID) || (mm == 0U))
    {
        return COLOR_BLACK;
    }

    uint32_t d = mm;
    uint32_t r = 0U;
    uint32_t g = 0U;
    uint32_t b = 0U;

    if (d < 200U)
    {
        d = 200U;
    }
    if (d > 4000U)
    {
        d = 4000U;
    }

    if (d < 1000U)
    {
        const uint32_t t = (d - 200U) * 255U / 800U;

        r = 255U;
        g = t;
    }
    else if (d < 2500U)
    {
        const uint32_t t = (d - 1000U) * 255U / 1500U;

        r = 255U - t;
        g = 255U;
    }
    else
    {
        const uint32_t t = (d - 2500U) * 255U / 1500U;

        g = 255U - t;
        b = t;
    }

    return RGB565(r >> 3, g >> 2, b >> 3);
}

/*
 * Bilinear upscale of the cols x rows depth map over the whole 240x240 panel.
 *
 * Source coordinates are Q8 (integer part + 8 bit fraction) so the four
 * neighbour weights stay within 16 bits. Pixels without a target (0xFFFF) and
 * zero depth contribute no weight; if all four neighbours are invalid the
 * output pixel stays black. That keeps the edges of objects smooth without
 * smearing "no target" across the image.
 */
static void render_depth(const struct tmf8829_frame_info *info)
{
    memset(framebuffer, 0, sizeof(framebuffer));

    if ((info->cols == 0U) || (info->rows == 0U) || (info->cols > TMF8829_COLS) || (info->rows > TMF8829_ROWS))
    {
        return;
    }

    const uint8_t cols = info->cols;
    const uint8_t rows = info->rows;

    static uint8_t col_lo[LCD_WIDTH], col_hi[LCD_WIDTH], col_f[LCD_WIDTH];
    static uint8_t row_lo[LCD_HEIGHT], row_hi[LCD_HEIGHT], row_f[LCD_HEIGHT];

    for (uint16_t x = 0U; x < LCD_WIDTH; x++)
    {
        if (cols <= 1U)
        {
            col_lo[x] = col_hi[x] = 0U;
            col_f[x] = 0U;
            continue;
        }

        const uint32_t sx = ((uint32_t)x * (uint32_t)(cols - 1U) * 256U) / (LCD_WIDTH - 1U);
        const uint32_t xi = sx >> 8;

        if (xi >= (uint32_t)(cols - 1U))
        {
            col_lo[x] = col_hi[x] = (uint8_t)(cols - 1U);
            col_f[x] = 0U;
        }
        else
        {
            col_lo[x] = (uint8_t)xi;
            col_hi[x] = (uint8_t)(xi + 1U);
            col_f[x] = (uint8_t)(sx & 0xFFU);
        }
    }

    for (uint16_t y = 0U; y < LCD_HEIGHT; y++)
    {
        if (rows <= 1U)
        {
            row_lo[y] = row_hi[y] = 0U;
            row_f[y] = 0U;
            continue;
        }

        const uint32_t sy = ((uint32_t)y * (uint32_t)(rows - 1U) * 256U) / (LCD_HEIGHT - 1U);
        const uint32_t yi = sy >> 8;

        if (yi >= (uint32_t)(rows - 1U))
        {
            row_lo[y] = row_hi[y] = (uint8_t)(rows - 1U);
            row_f[y] = 0U;
        }
        else
        {
            row_lo[y] = (uint8_t)yi;
            row_hi[y] = (uint8_t)(yi + 1U);
            row_f[y] = (uint8_t)(sy & 0xFFU);
        }
    }

    for (uint16_t y = 0U; y < LCD_HEIGHT; y++)
    {
        const uint8_t r0 = row_lo[y];
        const uint8_t r1 = row_hi[y];
        const uint32_t wy1 = row_f[y];
        const uint32_t wy0 = 256U - wy1;
        const uint16_t *const row_a = &depth[(size_t)r0 * cols];
        const uint16_t *const row_b = &depth[(size_t)r1 * cols];

        for (uint16_t x = 0U; x < LCD_WIDTH; x++)
        {
            const uint8_t c0 = col_lo[x];
            const uint8_t c1 = col_hi[x];
            const uint32_t wx1 = col_f[x];
            const uint32_t wx0 = 256U - wx1;

            const uint16_t v00 = row_a[c0];
            const uint16_t v01 = row_a[c1];
            const uint16_t v10 = row_b[c0];
            const uint16_t v11 = row_b[c1];
            const uint32_t w00 = wx0 * wy0;
            const uint32_t w01 = wx1 * wy0;
            const uint32_t w10 = wx0 * wy1;
            const uint32_t w11 = wx1 * wy1;

            uint32_t sum = 0U;
            uint32_t wsum = 0U;

            if ((v00 != TMF8829_DEPTH_INVALID) && (v00 != 0U))
            {
                sum += (uint32_t)v00 * w00;
                wsum += w00;
            }
            if ((v01 != TMF8829_DEPTH_INVALID) && (v01 != 0U))
            {
                sum += (uint32_t)v01 * w01;
                wsum += w01;
            }
            if ((v10 != TMF8829_DEPTH_INVALID) && (v10 != 0U))
            {
                sum += (uint32_t)v10 * w10;
                wsum += w10;
            }
            if ((v11 != TMF8829_DEPTH_INVALID) && (v11 != 0U))
            {
                sum += (uint32_t)v11 * w11;
                wsum += w11;
            }

            if (wsum == 0U)
            {
                continue;
            }

            fb_set_pixel(x, y, depth_color((uint16_t)(sum / wsum)));
        }
    }
}

static void render_color_bars(void)
{
    memset(framebuffer, 0, sizeof(framebuffer));

    for (uint16_t y = 0U; y < LCD_HEIGHT; y++)
    {
        const uint16_t color = (y < 60U) ? COLOR_RED : (y < 120U) ? COLOR_GREEN : (y < 180U) ? COLOR_BLUE : COLOR_WHITE;

        fb_fill_block(0U, y, LCD_WIDTH, 1U, color);
    }
}

int main(void)
{
    int led_ready = -ENODEV;

    printk("GD32VW553-IOT-V2 TMF8829 depth viewer\n");

    STRUCT_SECTION_FOREACH(device, dev)
    {
        printk("dev %s initialized=%d init_res=%u\n", dev->name, dev->state->initialized, dev->state->init_res);
    }

    if (gpio_is_ready_dt(&led))
    {
        led_ready = gpio_pin_configure_dt(&led, GPIO_OUTPUT_INACTIVE);
    }

    int lcd_ready = 0;

    if (device_is_ready(display))
    {
        const int ret = display_blanking_off(display);

        printk("LCD ready, blanking off: %d\n", ret);
        lcd_ready = 1;
        render_color_bars();
        (void)lcd_write_frame();
        k_msleep(800);
        memset(framebuffer, 0, sizeof(framebuffer));
        (void)lcd_write_frame();
    }
    else
    {
        printk("LCD device not ready\n");
    }

    printk("TMF8829 init...\n");

    if (sensor.init() < 0)
    {
        printk("TMF8829 bring-up failed, check SPI wiring and power\n");
        if (lcd_ready)
        {
            render_color_bars();
            (void)lcd_write_frame();
        }

        for (;;)
        {
            k_msleep(500);
            if (led_ready == 0)
            {
                (void)gpio_pin_toggle_dt(&led);
            }
        }
    }

    if (sensor.start() < 0)
    {
        printk("TMF8829 start failed\n");
        return 0;
    }

    printk("TMF8829 running\n");

    int64_t last_stat = k_uptime_get();
    uint32_t frames = 0U;

    for (;;)
    {
        struct tmf8829_frame_info info = {
            .cols = TMF8829_COLS,
            .rows = TMF8829_ROWS,
            .fp_mode = TMF8829_FPM_48X32,
            .status = 0U,
        };

        const int ret = sensor.read_depth(depth, PIXELS, FRAME_TIMEOUT_MS, &info);

        if (ret != 0)
        {
            printk("read_depth failed: %d\n", ret);
            k_msleep(10);
            continue;
        }

        if (lcd_ready)
        {
            render_depth(&info);
            const int lcd_err = lcd_write_frame();

            if (lcd_err != 0)
            {
                printk("lcd write failed: %d\n", lcd_err);
            }
        }

        frames++;

        if (led_ready == 0)
        {
            (void)gpio_pin_toggle_dt(&led);
        }

        const int64_t now = k_uptime_get();

        if ((now - last_stat) >= 2000)
        {
            const uint32_t elapsed = (uint32_t)(now - last_stat);

            printk("TMF8829 %ux%u, %u frames / %u ms, read %u ms\n", info.cols, info.rows, frames, elapsed,
                   sensor.last_read_ms());
            last_stat = now;
            frames = 0U;
        }
    }

    return 0;
}
