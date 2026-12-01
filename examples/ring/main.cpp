// SPDX-FileCopyrightText: 2026 Formula Student Team TMM (Technikum Mittweida Motorsport)
// SPDX-License-Identifier: GPL-3.0-or-later
//
// Minimal dual-ring example: two L9963T on one SPI bus of an ESP32-S3 (own NCS each),
// bottom one at device 1, top one at the ISOH port of the last device. Once per second:
// ring check (intact / where it is open) and cell voltages - which keep coming when a
// cable is pulled. Works with framework = arduino and framework = espidf.
// The full example project with the "ring" app is l9963e-esp32-example.

#include <stdio.h>

#include <L9963E_ESP32.hpp>

#ifdef ARDUINO
#include <Arduino.h>
#define OUT(...) Serial.printf(__VA_ARGS__)
#else
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#define OUT(...) printf(__VA_ARGS__)
#endif

static L9963E::Esp32Pins bottomPins()
{
    L9963E::Esp32Pins p(12, 11, 13, 10); // SCK, MOSI, MISO, CS of the bottom L9963T
    p.txen = 4;
    p.bne = 5;
    p.isofreq = 6;
    p.dis = 7;
    return p;
}

static L9963E::Esp32RingPins topPins()
{
    L9963E::Esp32RingPins p(9); // CS of the top L9963T; SCK/MOSI/MISO shared
    p.txen = 14;
    p.bne = 16;
    p.isofreq = 17;
    p.dis = 18;
    return p;
}

static L9963E::Esp32Chain bms(bottomPins(), L9963E::Config().devices(2).cells(0x3FFF));

static void start()
{
    bms.ring(topPins()); // dual ring: Config::dualRing() is set by this
    const L9963E::Status st = bms.begin();
    OUT("L9963E start: %s\n", L9963E::toString(st));
}

static void measure()
{
    l9963e_ring_status_t rs;
    const L9963E::Status rst = bms.ringCheck(rs);
    if (rs.intact) {
        OUT("ring intact\n");
    } else {
        OUT("ring OPEN above device %u (0 = bottom transceiver), via top: 0x%lX, lost: 0x%lX (%s)\n",
            rs.open_after, (unsigned long)rs.route_top, (unsigned long)rs.lost_mask, L9963E::toString(rst));
    }
    if (bms.convert() != L9963E_OK) {
        OUT("conversion failed\n");
        return;
    }
    for (uint8_t d = 1; d <= bms.chain().size(); d++) {
        l9963e_cells_t cells;
        if (bms.device(d).readCells(cells) == L9963E_OK) {
            OUT("dev %u: cell1 %lu uV%s\n", d, (unsigned long)cells.uv[0], cells.ready ? "" : " (not fresh)");
        }
    }
}

#ifdef ARDUINO
void setup()
{
    Serial.begin(115200);
    start();
}

void loop()
{
    if (bms.ready()) {
        measure();
    }
    delay(1000);
}
#else
extern "C" void app_main(void)
{
    start();
    for (;;) {
        if (bms.ready()) {
            measure();
        }
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
#endif
