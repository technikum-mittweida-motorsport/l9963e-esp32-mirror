/* SPDX-FileCopyrightText: 2026 Formula Student Team TMM (Technikum Mittweida Motorsport) */
/* SPDX-License-Identifier: GPL-3.0-or-later */
/**
 * @file L9963E_ESP32.hpp
 * @brief One object for an isoSPI chain on an ESP32: port + L9963E::Chain, no heap.
 *
 * @code
 *   #include <L9963E_ESP32.hpp>
 *
 *   L9963E::Esp32Pins pins(12, 11, 13, 10);   // SCK, MOSI, MISO, CS
 *   pins.txen = 4;                            // everything not set stays HARDWIRED
 *   pins.bne = 5;
 *   L9963E::Esp32Chain bms(pins, L9963E::Config().devices(2).cells(0x3FFF));
 *
 *   void setup() {
 *       if (bms.begin() != L9963E_OK) { ... }   // SPI + GPIOs, wake-up, addressing, config
 *   }
 *   void loop() {
 *       bms.convert();
 *       l9963e_cells_t cells;
 *       bms.device(1).readCells(cells);         // cells.uv[0] = cell 1 in microvolt
 *   }
 * @endcode
 *
 * Everything of the library is reachable through chain() (L9963E::Chain, see
 * l9963e/l9963e.hpp) and chain().handle() (C API).
 */
#ifndef L9963E_ESP32_HPP
#define L9963E_ESP32_HPP

#include <new>

#include "l9963e/l9963e.hpp"
#include "l9963e_esp32.h"

namespace L9963E
{

/// Pin value for "strapped on the board / not connected".
static const int HARDWIRED = L9963E_ESP32_PIN_HARDWIRED;

/// GPIO numbers of the connection ESP32 -> L9963T. Control pins default to HARDWIRED.
struct Esp32Pins {
    Esp32Pins(int sck_, int mosi_, int miso_, int cs_)
        : sck(sck_), mosi(mosi_), miso(miso_), cs(cs_), txen(HARDWIRED), bne(HARDWIRED), isofreq(HARDWIRED),
          txamp(HARDWIRED), dis(HARDWIRED), fault(HARDWIRED)
    {
    }
    int sck, mosi, miso, cs;                      ///< SPI (required)
    int txen, bne, isofreq, txamp, dis, fault;    ///< L9963T control pins / FAULT line
};

// -------------------------------------------------------------------------------------
/// ESP32 port and chain in one object. Create it once (global or static), call begin().
// -------------------------------------------------------------------------------------
class Esp32Chain
{
public:
    Esp32Chain(const Esp32Pins &pins, const Config &cfg) : cfg_(cfg), chain_(nullptr), hw_err_(ESP_OK)
    {
        l9963e_esp32_cfg_default(&hw_);
        hw_.pin_sck = pins.sck;
        hw_.pin_mosi = pins.mosi;
        hw_.pin_miso = pins.miso;
        hw_.pin_cs = pins.cs;
        hw_.pin_txen = pins.txen;
        hw_.pin_bne = pins.bne;
        hw_.pin_isofreq = pins.isofreq;
        hw_.pin_txamp = pins.txamp;
        hw_.pin_dis = pins.dis;
        hw_.pin_fault = pins.fault;
    }
    ~Esp32Chain() { end(); }
    Esp32Chain(const Esp32Chain &) = delete;
    Esp32Chain &operator=(const Esp32Chain &) = delete;

    /// Hardware settings beyond the pins (SPI host, clock, thread_safe, log level, ...).
    /// Change them before begin().
    l9963e_esp32_cfg_t &hw() { return hw_; }
    /// Library configuration used by the next begin().
    Config &config() { return cfg_; }

    /// Initialise SPI and GPIOs, create the chain and (if @p start) run the blocking
    /// start-up: wake-up, addressing, configuration + read-back.
    /// L9963E_ERR_PORT if the ESP32 side failed (see hwError()).
    Status begin(bool start = true)
    {
        end();
        hw_err_ = l9963e_esp32_init(&port_, &hw_);
        if (hw_err_ != ESP_OK) {
            return L9963E_ERR_PORT;
        }
        chain_ = new (static_cast<void *>(chain_mem_)) Chain(*l9963e_esp32_port(&port_), cfg_);
        if (chain_->initStatus() != L9963E_OK) {
            return chain_->initStatus();
        }
        return start ? chain_->start() : L9963E_OK;
    }

    /// Destroy the chain and release SPI/GPIO resources (begin() may be called again).
    void end()
    {
        if (chain_ != nullptr) {
            chain_->~Chain();
            chain_ = nullptr;
            l9963e_esp32_deinit(&port_);
        }
    }

    /// true after a successful hardware init in begin()
    bool ready() const { return chain_ != nullptr; }
    /// ESP-IDF error of the last begin() (ESP_OK if the hardware init worked)
    esp_err_t hwError() const { return hw_err_; }

    /// The chain (valid after begin()).
    Chain &chain() { return *chain_; }
    Device device(uint8_t number) { return chain_->device(number); }
    /// conversion of all devices at once, waits until done
    Status convert(bool gpios = false) { return chain_->convert(gpios); }
    const l9963e_stats_t &stats() const { return chain_->stats(); }

    /// FAULT line level (true = fault), false if FAULT is hard-wired
    bool faultLine() const { return l9963e_esp32_fault_active(&port_); }
    /// the port, e.g. for a second handle in C code
    const l9963e_port_t *port() const { return l9963e_esp32_port(&port_); }

private:
    Config cfg_;
    l9963e_esp32_cfg_t hw_;
    l9963e_esp32_t port_ = l9963e_esp32_t();
    alignas(Chain) unsigned char chain_mem_[sizeof(Chain)];
    Chain *chain_;
    esp_err_t hw_err_;
};

} // namespace L9963E

#endif // L9963E_ESP32_HPP
