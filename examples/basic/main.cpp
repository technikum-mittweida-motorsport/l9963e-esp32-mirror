// SPDX-FileCopyrightText: 2026 Formula Student Team TMM (Technikum Mittweida Motorsport)
// SPDX-License-Identifier: GPL-3.0-or-later
//
// Minimal example: one L9963T on an ESP32-S3, two L9963E, cell voltages once per second.
// Works with framework = arduino and framework = espidf. Adapt the pins to your board.
// The full example project is l9963e-esp32-example.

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

static L9963E::Esp32Pins pins()
{
    L9963E::Esp32Pins p(12, 11, 13, 10); // SCK, MOSI, MISO, CS
    p.txen = 4;
    p.bne = 5;
    p.isofreq = 6;
    p.dis = 7;                // TXAMP and FAULT stay HARDWIRED
    return p;
}

static L9963E::Esp32Chain bms(pins(), L9963E::Config().devices(2).cells(0x3FFF));

static void start()
{
    const L9963E::Status st = bms.begin();
    OUT("L9963E start: %s\n", L9963E::toString(st));
}

static void measure()
{
    if (bms.convert() != L9963E_OK) {
        OUT("conversion failed\n");
        return;
    }
    for (uint8_t d = 1; d <= bms.chain().size(); d++) {
        l9963e_cells_t cells;
        if (bms.device(d).readCells(cells) == L9963E_OK) {
            OUT("dev %u: cell1 %lu uV, sum %lu uV\n", d, (unsigned long)cells.uv[0], (unsigned long)cells.vsum_uv);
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
    measure();
    delay(1000);
}
#else
extern "C" void app_main(void)
{
    start();
    for (;;) {
        measure();
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
#endif
