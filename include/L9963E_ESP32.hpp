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
 *
 * Dual access ring (second L9963T at the top of the chain, l9963e-lib docs/ring.md):
 * @code
 *   L9963E::Esp32RingPins top(9);              // NCS of the top L9963T, same SCK/MOSI/MISO
 *   top.txen = 14; top.bne = 16;               // its own control pins (others HARDWIRED)
 *   bms.ring(top);                             // before begin(); sets Config::dualRing()
 *   bms.begin();                               // both transceivers, addressing, ring check
 *   l9963e_ring_status_t rs;
 *   bms.ringCheck(rs);                         // cyclically: rs.intact, rs.open_after
 * @endcode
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

/// Pins of the second (top) L9963T of a dual ring. By default it shares the SPI bus of the
/// bottom transceiver (the L9963T drives SDO only while its NCS is low): only NCS and the
/// control pins are its own. Set sck/mosi/miso (and host) for a separate bus.
struct Esp32RingPins {
    explicit Esp32RingPins(int cs_)
        : cs(cs_), txen(HARDWIRED), bne(HARDWIRED), isofreq(HARDWIRED), txamp(HARDWIRED), dis(HARDWIRED),
          sck(HARDWIRED), mosi(HARDWIRED), miso(HARDWIRED), host(SPI2_HOST)
    {
    }
    int cs;                                       ///< NCS of the top L9963T (required, not the bottom one's)
    int txen, bne, isofreq, txamp, dis;           ///< its control pins
    int sck, mosi, miso;                          ///< HARDWIRED = share the bottom transceiver's bus
    spi_host_device_t host;                       ///< SPI peripheral of a separate bus
};

// -------------------------------------------------------------------------------------
/// ESP32 port and chain in one object. Create it once (global or static), call begin().
// -------------------------------------------------------------------------------------
class Esp32Chain
{
public:
    Esp32Chain(const Esp32Pins &pins, const Config &cfg)
        : cfg_(cfg), chain_(nullptr), hw_err_(ESP_OK), ring_(false), ring_pins_(L9963E_ESP32_PIN_HARDWIRED),
          top_up_(false)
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

    /// Add the top L9963T of a dual ring (before begin()). Switches Config::dualRing() on.
    Esp32Chain &ring(const Esp32RingPins &top)
    {
        ring_ = true;
        ring_pins_ = top;
        cfg_.dualRing(true, cfg_.raw().chain.ring_failover);
        return *this;
    }
    /// Back to a single transceiver (takes effect at the next begin()).
    Esp32Chain &noRing()
    {
        ring_ = false;
        cfg_.dualRing(false);
        return *this;
    }
    bool ringEnabled() const { return ring_; }

    /// Initialise SPI and GPIOs, create the chain and (if @p start) run the blocking
    /// start-up: wake-up, addressing, configuration + read-back.
    /// L9963E_ERR_PORT if the ESP32 side failed (see hwError()).
    Status begin(bool start = true)
    {
        end();
        if (ring_ && ((ring_pins_.cs < 0) || (ring_pins_.cs == hw_.pin_cs))) {
            hw_err_ = ESP_ERR_INVALID_ARG; // the top transceiver needs its own NCS
            return L9963E_ERR_PORT;
        }
        hw_err_ = l9963e_esp32_init(&port_, &hw_);
        if (hw_err_ != ESP_OK) {
            return L9963E_ERR_PORT;
        }
        if (ring_) {
            const l9963e_esp32_cfg_t top = topConfig();
            hw_err_ = l9963e_esp32_init(&port_top_, &top);
            if (hw_err_ != ESP_OK) {
                l9963e_esp32_deinit(&port_);
                return L9963E_ERR_PORT;
            }
            top_up_ = true;
        }
        chain_ = new (static_cast<void *>(chain_mem_)) Chain(*l9963e_esp32_port(&port_), cfg_);
        if (chain_->initStatus() != L9963E_OK) {
            return chain_->initStatus();
        }
        if (ring_) {
            const Status st = chain_->ringAttach(*l9963e_esp32_port(&port_top_));
            if (st != L9963E_OK) {
                return st;
            }
        }
        return start ? chain_->start() : L9963E_OK;
    }

    /// Destroy the chain and release SPI/GPIO resources (begin() may be called again).
    void end()
    {
        if (chain_ != nullptr) {
            chain_->~Chain();
            chain_ = nullptr;
        }
        if (top_up_) { // first: it may sit on the bus the bottom port owns
            l9963e_esp32_deinit(&port_top_);
            top_up_ = false;
        }
        if (port_.ready) {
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

    // --- dual ring --------------------------------------------------------------------
    /// probe both ends, update the routing (call cyclically, e.g. once per second)
    Status ringCheck(l9963e_ring_status_t &status) { return chain_->ringCheck(status); }
    /// result of the last check (start-up, ringCheck() or automatic failover)
    l9963e_ring_status_t ringStatus() const { return chain_->ringStatus(); }
    /// port of the top transceiver (NULL without ring)
    const l9963e_port_t *portTop() const { return top_up_ ? l9963e_esp32_port(&port_top_) : nullptr; }
    /// hardware configuration the top transceiver gets (derived from hw() and the ring pins)
    l9963e_esp32_cfg_t topConfig() const
    {
        l9963e_esp32_cfg_t t = hw_; // same clock, NCS timing, phy, input pull-downs
        t.pin_cs = ring_pins_.cs;
        t.pin_txen = ring_pins_.txen;
        t.pin_bne = ring_pins_.bne;
        t.pin_isofreq = ring_pins_.isofreq;
        t.pin_txamp = ring_pins_.txamp;
        t.pin_dis = ring_pins_.dis;
        t.pin_fault = L9963E_ESP32_PIN_HARDWIRED; // FAULT comes from the bottom device
        t.thread_safe = false;                    // the bottom port's lock covers both
        t.log_level = -1;                         // library messages go through the bottom port
        if (ring_pins_.sck >= 0) {
            t.pin_sck = ring_pins_.sck;
            t.pin_mosi = ring_pins_.mosi;
            t.pin_miso = ring_pins_.miso;
            t.spi_host = ring_pins_.host;
            t.bus_shared = false;
        } else {
            t.bus_shared = true; // device on the bus of the bottom transceiver
        }
        return t;
    }

private:
    Config cfg_;
    l9963e_esp32_cfg_t hw_;
    l9963e_esp32_t port_ = l9963e_esp32_t();
    l9963e_esp32_t port_top_ = l9963e_esp32_t();
    alignas(Chain) unsigned char chain_mem_[sizeof(Chain)];
    Chain *chain_;
    esp_err_t hw_err_;
    bool ring_;
    Esp32RingPins ring_pins_;
    bool top_up_;
};

} // namespace L9963E

#endif // L9963E_ESP32_HPP
