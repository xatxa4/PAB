/*
 * Copyright (c) 2026 xatxa4 <https://github.com/xatxa4/PAB>
 *
 * Original to this project.
 *
 * SPDX-License-Identifier: MIT
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
 * THE SOFTWARE.
 */

#include "display.h"

#include <stdint.h>
#include <stdio.h>

#include "pico/stdlib.h"
#include "hardware/gpio.h"
#include "hardware/i2c.h"

#include "display_images.h"

#ifndef DISPLAY_I2C
#define DISPLAY_I2C             i2c0
#endif
#ifndef DISPLAY_SDA_PIN
#define DISPLAY_SDA_PIN         4
#endif
#ifndef DISPLAY_SCL_PIN
#define DISPLAY_SCL_PIN         5
#endif
#ifndef DISPLAY_I2C_ADDRESS
#define DISPLAY_I2C_ADDRESS     0x3C    // some modules are strapped to 0x3D
#endif
#ifndef DISPLAY_I2C_HZ
#define DISPLAY_I2C_HZ          400000
#endif

// How long the picture stays up.
#ifndef DISPLAY_ON_MS
#define DISPLAY_ON_MS           5000
#endif

// 0 for the SSD1306. Its lookalike SH1106 (most 1.3" modules) has 132 columns
// of memory and shows the middle 128: set 2 if the picture sits two pixels off.
#ifndef DISPLAY_COLUMN_OFFSET
#define DISPLAY_COLUMN_OFFSET   0
#endif

#define DISPLAY_WIDTH           128
#define DISPLAY_PAGES           8       // of 8 rows each

// The panel's supply and reset settle well within this after a cold start.
#define DISPLAY_POWER_UP_MS     100

// Never the blocking calls: a panel holding the bus would hang the box. A page
// takes 2.9ms at 400kHz, a command well under 1ms.
#define DISPLAY_PAGE_TIMEOUT_US     10000
#define DISPLAY_COMMAND_TIMEOUT_US  1000

// The switch-off is worth repeating if the bus glitches, but not forever.
#define DISPLAY_OFF_ATTEMPTS    5
#define DISPLAY_OFF_RETRY_MS    100

// First byte of every write: what follows is commands, or picture data.
#define CONTROL_COMMANDS        0x00
#define CONTROL_DATA            0x40

static const uint8_t init_commands[] = {
    CONTROL_COMMANDS,
    0xAE,           // off while it is set up: its memory is noise at power on
    0xD5, 0x80,     // clock divider and oscillator, as at reset
    0xA8, 0x3F,     // 64 rows
    0xD3, 0x00,     // no vertical offset
    0x40,           // start at row 0
    0x8D, 0x14,     // charge pump on; the module has no other panel supply
    0x20, 0x02,     // page addressing, which the SH1106 has as well
    0xA1, 0xC8,     // both axes flipped: upright with the pins at the top
    0xDA, 0x12,     // row wiring of a 128x64 panel
    0x81, 0xCF,     // contrast
    0xD9, 0xF1,     // precharge, for the charge pump
    0xDB, 0x40,     // VCOMH level
    0x2E,           // no scrolling
    0xA4, 0xA6,     // show memory, not inverted
};
static const uint8_t on_commands[]  = { CONTROL_COMMANDS, 0xAF };
static const uint8_t off_commands[] = { CONTROL_COMMANDS, 0xAE, 0x8D, 0x10 };   // and the charge pump

static bool bus_write(const uint8_t * data, size_t len, uint timeout_us){
    return i2c_write_timeout_us(DISPLAY_I2C, DISPLAY_I2C_ADDRESS, data, len,
                                false, timeout_us) == (int) len;
}

#define send_commands(commands) \
    bus_write((commands), sizeof(commands), DISPLAY_COMMAND_TIMEOUT_US)

// The panel wants a byte per column of 8 rows, top row in the low bit; the
// image has a byte per 8 columns of one row, left column in the high bit.
static bool draw_page(const uint8_t * image, unsigned page){
    const uint8_t position[] = {
        CONTROL_COMMANDS,
        (uint8_t) (0xB0 | page),
        (uint8_t) (0x00 | (DISPLAY_COLUMN_OFFSET & 0x0F)),
        (uint8_t) (0x10 | (DISPLAY_COLUMN_OFFSET >> 4)),
    };

    uint8_t data[1 + DISPLAY_WIDTH];
    data[0] = CONTROL_DATA;
    for (unsigned x = 0; x < DISPLAY_WIDTH; x++){
        uint8_t column = 0;
        for (unsigned y = 0; y < 8; y++){
            uint8_t row = image[(page * 8 + y) * (DISPLAY_WIDTH / 8) + x / 8];
            if (row & (0x80u >> (x % 8))) column |= (uint8_t) (1u << y);
        }
        data[1 + x] = column;
    }

    return send_commands(position)
        && bus_write(data, sizeof(data), DISPLAY_PAGE_TIMEOUT_US);
}

// Timer interrupt, so it works the same whoever owns the main loop. Five bytes
// on the bus, ~0.12ms, and the I2S refill interrupt preempts it.
static int64_t display_off(alarm_id_t id, void * user_data){
    (void) id;
    (void) user_data;
    static unsigned attempts;
    if (send_commands(off_commands) || ++attempts >= DISPLAY_OFF_ATTEMPTS) return 0;
    return DISPLAY_OFF_RETRY_MS * 1000;     // again, this long from now
}

void display_show_mode(app_mode_t mode){
    const uint8_t * image = mode == APP_MODE_USB_DAC ? display_image_usb
                                                     : display_image_bluetooth;

    i2c_init(DISPLAY_I2C, DISPLAY_I2C_HZ);
    gpio_set_function(DISPLAY_SDA_PIN, GPIO_FUNC_I2C);
    gpio_set_function(DISPLAY_SCL_PIN, GPIO_FUNC_I2C);
    // The module has its own pull-ups. These keep the bus idle without one.
    gpio_pull_up(DISPLAY_SDA_PIN);
    gpio_pull_up(DISPLAY_SCL_PIN);

    sleep_until(from_us_since_boot(DISPLAY_POWER_UP_MS * 1000ull));

    if (!send_commands(init_commands)){
        printf("DISPLAY         : none found\n");
        return;
    }

    bool ok = true;
    for (unsigned page = 0; ok && page < DISPLAY_PAGES; page++){
        ok = draw_page(image, page);
    }
    // Armed before the panel lights up, so it cannot be left on.
    ok = ok && add_alarm_in_ms(DISPLAY_ON_MS, display_off, NULL, true) > 0
            && send_commands(on_commands);
    printf("DISPLAY         : %s\n", ok ? "showing the input" : "stopped answering");
}
