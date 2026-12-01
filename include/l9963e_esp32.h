/* SPDX-FileCopyrightText: 2026 Formula Student Team TMM (Technikum Mittweida Motorsport) */
/* SPDX-License-Identifier: GPL-3.0-or-later */
/**
 * @file l9963e_esp32.h
 * @brief ESP32 port of the L9963E library (Arduino and ESP-IDF).
 *
 * Provides the l9963e_port_t of the library on an ESP32: SPI master with NCS as a GPIO
 * (one NCS window per call, cs_lead_us / cs_lag_us around the clock), esp_timer as microsecond counter, GPIOs for the
 * L9963T control pins. Uses only ESP-IDF drivers, so it works with framework = arduino
 * (core 2.x / IDF 4.4 and core 3.x / IDF 5.x) and framework = espidf.
 *
 * Every control pin is optional: set it to L9963E_ESP32_PIN_HARDWIRED when it is strapped
 * on the board (or not connected). The matching capability is then reported as missing and
 * the library picks the strategy that works without it (docs/porting.md of l9963e-lib).
 *
 * @code
 *   l9963e_esp32_cfg_t hw;
 *   l9963e_esp32_cfg_default(&hw);
 *   hw.pin_sck = 12; hw.pin_mosi = 11; hw.pin_miso = 13; hw.pin_cs = 10;
 *   hw.pin_txen = 4; hw.pin_bne = 5;               // others stay HARDWIRED
 *
 *   static l9963e_esp32_t port;                    // must not move after init
 *   ESP_ERROR_CHECK(l9963e_esp32_init(&port, &hw));
 *   l9963e_init(&chain, l9963e_esp32_port(&port), &cfg);
 * @endcode
 *
 * Dual access ring (l9963e-lib docs/ring.md): a second port instance for the top L9963T,
 * usually on the same bus (the L9963T drives SDO only while its NCS is low):
 * @code
 *   l9963e_esp32_cfg_t top = hw;                   // same host, pins, clock
 *   top.bus_shared = true;                         // the bottom port created the bus
 *   top.pin_cs = 9; top.pin_txen = 14; top.pin_bne = 16;
 *   top.pin_isofreq = top.pin_txamp = top.pin_dis = top.pin_fault = L9963E_ESP32_PIN_HARDWIRED;
 *   top.thread_safe = false; top.log_level = -1;   // lock and log of the bottom port serve both
 *   static l9963e_esp32_t port_top;
 *   ESP_ERROR_CHECK(l9963e_esp32_init(&port_top, &top));
 *   cfg.chain.dual_ring = true;
 *   l9963e_init(&chain, l9963e_esp32_port(&port), &cfg);
 *   l9963e_ring_attach(&chain, l9963e_esp32_port(&port_top));
 * @endcode
 * Deinit the top port first when it shares the bus of the bottom one.
 */
#ifndef L9963E_ESP32_H
#define L9963E_ESP32_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "driver/spi_master.h"
#include "esp_err.h"
#include "l9963e/l9963e.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Pin number for "this pin is strapped on the board / not connected to the ESP32". */
#define L9963E_ESP32_PIN_HARDWIRED (-1)

/** Default SPI host: SPI3 where it exists, so Arduino's default `SPI` (SPI2/FSPI) stays free. */
#if defined(SOC_SPI_PERIPH_NUM) && (SOC_SPI_PERIPH_NUM > 2)
#define L9963E_ESP32_DEFAULT_HOST SPI3_HOST
#else
#define L9963E_ESP32_DEFAULT_HOST SPI2_HOST
#endif

/** Hardware configuration. Start from l9963e_esp32_cfg_default(). */
typedef struct {
    /* ---- SPI ---------------------------------------------------------------------- */
    spi_host_device_t spi_host; /**< SPI peripheral (default L9963E_ESP32_DEFAULT_HOST) */
    int pin_sck;                /**< SCK GPIO (required) */
    int pin_mosi;               /**< MOSI GPIO -> L9963T SDI (required) */
    int pin_miso;               /**< MISO GPIO <- L9963T SDO (required) */
    int pin_cs;                 /**< NCS GPIO, driven by software around each transfer (required) */
    /** NCS low -> first SCK edge and last SCK edge -> NCS high, in microseconds (default 2).
     *  The ESP32 hardware CS gives only about half a clock here, and the L9963T then drops the
     *  frame (bench 2026-12-01, AEK-COM-ISOSPI1); software NCS with these gaps works. */
    uint8_t cs_lead_us;
    uint8_t cs_lag_us;
    uint32_t clock_hz;          /**< SPI clock, default 2 MHz (isoSPI itself runs at 333 kbit/s or 2.66 Mbit/s) */
    /** true: the bus was already initialised by other code (spi_bus_initialize with DMA);
     *  only the device is added, the bus is not freed in deinit. */
    bool bus_shared;
    /** Largest number of 40-bit frames in one CS window (burst reads with direct SPI: 18).
     *  Sizes the DMA buffers; default 20. */
    uint8_t max_frames_per_xfer;

    /* ---- L9963T control pins (GPIO number or L9963E_ESP32_PIN_HARDWIRED) ------------ */
    int pin_txen;    /**< out TXEN: 1 = transmit, 0 = only read the answer queue */
    int pin_bne;     /**< in  BNE: answer queue not empty (needs pin_txen) */
    int pin_isofreq; /**< out ISOFREQ: 1 = fast 2.66 Mbit/s; hard-wired = chain stays slow unless strapped high */
    int pin_txamp;   /**< out TXAMP: 1 = high isoSPI amplitude */
    int pin_dis;     /**< out DIS: 1 = transceiver in low-power mode */
    int pin_fault;   /**< in  FAULT line of the bottom L9963E */
    bool fault_active_low; /**< true if a board inverts the FAULT line (library expects 1 = fault) */
    bool inputs_pulldown;  /**< enable the internal pull-down on BNE/FAULT (default false) */

    /* ---- library interface ------------------------------------------------------------ */
    l9963e_phy_t phy;      /**< default L9963E_PHY_L9963T */
    uint16_t pin_setup_ns; /**< caps.pin_setup_ns, 0 = library default (2000 ns) */
    /** Create a FreeRTOS mutex for lock/unlock: needed only if several tasks use the chain. */
    bool thread_safe;
    /** Library messages to ESP_LOG (tag "l9963e") up to this level; -1 = no log callback. */
    int log_level;
} l9963e_esp32_cfg_t;

/** Port instance. Keep it alive and at the same address as long as the library uses it. */
typedef struct {
    l9963e_port_t port;         /**< passed to l9963e_init() via l9963e_esp32_port() */
    l9963e_esp32_cfg_t cfg;     /**< copy of the configuration */
    spi_device_handle_t spi;    /**< SPI device handle (NULL before init) */
    uint8_t *tx_buf;            /**< DMA-capable bounce buffers */
    uint8_t *rx_buf;
    size_t buf_len;
    void *mutex;                /**< SemaphoreHandle_t when thread_safe */
    bool bus_owned;             /**< this port initialised the bus */
    bool ready;                 /**< init succeeded; pin and SPI calls before that are ignored */
} l9963e_esp32_t;

/** Fill @p cfg with defaults: all pins unset (-1 = hard-wired), 2 MHz, L9963T, no mutex, log up to WARN. */
void l9963e_esp32_cfg_default(l9963e_esp32_cfg_t *cfg);

/**
 * Initialise SPI bus/device and GPIOs, drive the start-up levels (DIS low, TXEN high,
 * ISOFREQ low, TXAMP low) and fill the port. Call before l9963e_init().
 * @return ESP_OK, ESP_ERR_INVALID_ARG (missing SPI pin, invalid GPIO, BNE without TXEN),
 *         ESP_ERR_NO_MEM or the error of the SPI driver.
 */
esp_err_t l9963e_esp32_init(l9963e_esp32_t *dev, const l9963e_esp32_cfg_t *cfg);

/** The port for l9963e_init() (NULL if init failed). */
const l9963e_port_t *l9963e_esp32_port(const l9963e_esp32_t *dev);

/** Remove the SPI device (and the bus if this port created it), free buffers and mutex. */
void l9963e_esp32_deinit(l9963e_esp32_t *dev);

/** Current level of the FAULT input (true = fault), false if FAULT is hard-wired. */
bool l9963e_esp32_fault_active(const l9963e_esp32_t *dev);

#ifdef __cplusplus
}
#endif

#endif /* L9963E_ESP32_H */
