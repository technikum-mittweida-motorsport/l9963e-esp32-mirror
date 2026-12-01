# l9963e-esp32

ESP32 port of the TMM [L9963E library](https://git.hs-mittweida.de/tmm-racedeveloping/software/accumulator-management-system/l9963e-lib)
as a PlatformIO library: SPI, microsecond timer and GPIOs for the **L9963T** isoSPI
transceiver, plus the C++ class `L9963E::Esp32Chain`. One `lib_deps` line brings in the
library and the hardware side; you write only application code.

- framework **Arduino** (core 2.x / ESP-IDF 4.4 and core 3.x / ESP-IDF 5.x) and **ESP-IDF**
- ESP32-S3 and ESP32 tested by compilation; other ESP32 variants should work (C3: only SPI2)
- every L9963T control pin (TXEN, BNE, ISOFREQ, TXAMP, DIS) and FAULT can be set to
  `HARDWIRED` when it is strapped on the board
- dual access ring: a second L9963T at the top of the chain on the same SPI bus
  (`Esp32Chain::ring()`), automatic failover on an open isoSPI cable

Ready-made project to start from:
[l9963e-esp32-example](https://git.hs-mittweida.de/tmm-racedeveloping/software/accumulator-management-system/l9963e-esp32-example),
with the apps `monitor`, `bringup` (first start, PASS/FAIL per step), `console` (commands over
serial), `hil` (the 14 HIL tests of the library on the ESP32), `ring` (dual ring with a
guided cable test) and the bench procedure
`docs/hardware-test-plan.md`.

## Use it in a project

`platformio.ini`:

```ini
lib_deps =
    https://git.hs-mittweida.de/tmm-racedeveloping/software/accumulator-management-system/l9963e-esp32.git#v0.2.0
```

`l9963e-lib` comes in automatically (pinned version, see `library.json`). Both repositories
are private on the HS Mittweida GitLab: `git clone` of them must work on your machine
(Git Credential Manager or `glab auth login`), PlatformIO uses the same git.

Code (Arduino):

```cpp
#include <L9963E_ESP32.hpp>

L9963E::Esp32Pins pins() {
    L9963E::Esp32Pins p(12, 11, 13, 10);   // SCK, MOSI, MISO, CS
    p.txen = 4;  p.bne = 5;  p.isofreq = 6;  p.dis = 7;
    return p;                              // TXAMP, FAULT: HARDWIRED
}
L9963E::Esp32Chain bms(pins(), L9963E::Config().devices(2).cells(0x3FFF).vcellLimits(2800, 4200));

void setup() {
    Serial.begin(115200);
    Serial.printf("start: %s\n", L9963E::toString(bms.begin()));
}

void loop() {
    bms.convert();
    l9963e_cells_t cells;
    if (bms.device(1).readCells(cells) == L9963E_OK) {
        Serial.printf("cell 1: %lu uV\n", (unsigned long)cells.uv[0]);
    }
    delay(1000);
}
```

Everything else of the library: `bms.chain()` (`L9963E::Chain`: balancing, faults, open wire,
self checks, GPIOs, ...), `bms.chain().handle()` for the C API. Library documentation:
`docs/` of l9963e-lib (getting-started, configuration, diagnostics).

Plain C / ESP-IDF without the class:

```c
#include "l9963e_esp32.h"

static l9963e_esp32_t port;   /* must stay at this address */
static l9963e_t chain;

l9963e_esp32_cfg_t hw;
l9963e_esp32_cfg_default(&hw);
hw.pin_sck = 12; hw.pin_mosi = 11; hw.pin_miso = 13; hw.pin_cs = 10;
hw.pin_txen = 4; hw.pin_bne = 5;
ESP_ERROR_CHECK(l9963e_esp32_init(&port, &hw));

l9963e_config_t cfg;
l9963e_config_default(&cfg);
cfg.chain.n_devices = 2;
l9963e_init(&chain, l9963e_esp32_port(&port), &cfg);
l9963e_chain_start_blocking(&chain);
```

## Dual access ring

A second L9963T at the ISOH port of the last device (l9963e-lib `docs/ring.md`). By default it
shares SCK/MOSI/MISO with the first one - the L9963T drives SDO only while its NCS is low - and
gets its own NCS and control pins:

```cpp
L9963E::Esp32RingPins top(9);            // NCS of the top L9963T
top.txen = 14; top.bne = 16; top.isofreq = 17; top.dis = 18;
bms.ring(top);                           // before begin(); switches Config::dualRing() on
bms.begin();                             // both ports, addressing from the bottom, ring check

l9963e_ring_status_t rs;
bms.ringCheck(rs);                       // cyclically: rs.intact, rs.open_after, rs.lost_mask
```

`top.sck/mosi/miso` + `top.host` put it on a separate SPI bus instead. The top port takes clock,
NCS timing and PHY from `hw()`, has no FAULT input and uses the bottom port's lock and log
(`topConfig()` shows what it gets). In C: a second `l9963e_esp32_t` with `bus_shared = true`
and `l9963e_ring_attach()` (see `l9963e_esp32.h`); deinit the top port first.
`examples/ring` is a minimal example.

## Hardware settings

`bms.hw()` (before `begin()`) or `l9963e_esp32_cfg_t`:

| Field | Default | Meaning |
|---|---|---|
| `spi_host` | `SPI3_HOST` (`SPI2_HOST` on chips with two SPIs) | SPI3 keeps Arduino's `SPI` (SPI2) free for other devices |
| `pin_sck/mosi/miso/cs` | – (required) | MOSI → L9963T SDI, MISO ← SDO, CS → NCS. NCS is a GPIO driven by the port around each transfer (one window per frame). |
| `cs_lead_us` / `cs_lag_us` | 2 / 2 | NCS low → first SCK edge and last SCK edge → NCS high. The ESP32 hardware CS gives only about half a clock; the L9963T then drops the frame (found on the bench). |
| `clock_hz` | 2 MHz | SPI clock, mode 1 (CPOL 0, CPHA 1) |
| `bus_shared` | false | true: bus already initialised elsewhere (with DMA); only the device is added |
| `pin_txen` | HARDWIRED | output, start level high |
| `pin_bne` | HARDWIRED | input; needs `pin_txen` |
| `pin_isofreq` | HARDWIRED | output, start level low (slow); needed for `isoFast()` |
| `pin_txamp` | HARDWIRED | output, start level low |
| `pin_dis` | HARDWIRED | output, start level low (transceiver on) |
| `pin_fault` | HARDWIRED | input, `fault_active_low` if the board inverts it |
| `inputs_pulldown` | false | internal pull-down on BNE/FAULT |
| `thread_safe` | false | FreeRTOS mutex around every transaction (several tasks use the chain) |
| `log_level` | `L9963E_LOG_WARN` | library messages via `ESP_LOG` (tag `l9963e`), -1 = off |
| `max_frames_per_xfer` | 20 | size of the DMA buffers (bursts with direct SPI need 18) |
| `phy` | `L9963E_PHY_L9963T` | `L9963E_PHY_DIRECT_SPI` for an L9963E with SPIEN = 1 at the SPI |

Which pins the library can use decides the protocol (l9963e-lib `docs/timing.md`):

| Connected | Strategy |
|---|---|
| TXEN + BNE | event driven: waits for BNE, fastest |
| TXEN | pipelined, last answer fetched with TXEN low |
| neither | pipelined with one harmless dummy frame per transaction |

Long waits (start-up, conversions) use `vTaskDelay`, so other tasks and the watchdog keep
running; short gaps between frames are busy waits with `esp_timer`.

## First test on hardware

Use the apps of l9963e-esp32-example: `bringup` checks start-up, chip IDs, cells, VTREF, self
test, open wire, link errors, speed switch, FAULT input and sleep step by step; `hil` runs the
library's HIL suite. The full procedure (pin strategies, long run, fault cases, oscilloscope) is
`docs/hardware-test-plan.md` there. Results go into the hardware column of l9963e-lib
`docs/test-matrix.md`.

## Layout

```
include/l9963e_esp32.h     C API: configuration and port
include/L9963E_ESP32.hpp   L9963E::Esp32Chain, L9963E::Esp32Pins, L9963E::Esp32RingPins
src/l9963e_esp32.c         port implementation (ESP-IDF drivers only)
examples/basic/            minimal example (Arduino + ESP-IDF)
examples/ring/             minimal dual-ring example
```

Build check: `pio ci examples/basic --lib . --board esp32-s3-devkitc-1 -O framework=arduino`
(same for `examples/ring`).

## License

GPL-3.0-or-later like the library, see [LICENSE](LICENSE) and [LICENSE-TMM.md](LICENSE-TMM.md).
Written by Moritz Kockert for Formula Student Team TMM.
