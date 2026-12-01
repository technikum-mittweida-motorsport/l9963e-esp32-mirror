/* SPDX-FileCopyrightText: 2026 Formula Student Team TMM (Technikum Mittweida Motorsport) */
/* SPDX-License-Identifier: GPL-3.0-or-later */
/**
 * @file l9963e_esp32.c
 * @brief ESP32 port of the L9963E library, see l9963e_esp32.h.
 */
#include "l9963e_esp32.h"

#include <string.h>

#include "driver/gpio.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

static const char *TAG = "l9963e";

/* ---- callbacks ------------------------------------------------------------------------ */

static l9963e_status_t esp32_spi_xfer(void *ctx, const uint8_t *tx, uint8_t *rx, size_t len)
{
    l9963e_esp32_t *d = (l9963e_esp32_t *)ctx;
    spi_transaction_t t;
    esp_err_t err;

    if (!d->ready || (tx == NULL) || (len == 0u)) {
        return L9963E_ERR_PORT;
    }
    if (len > d->buf_len) {
        ESP_LOGE(TAG, "transfer of %u bytes exceeds the buffer (%u): raise max_frames_per_xfer",
                 (unsigned)len, (unsigned)d->buf_len);
        return L9963E_ERR_PORT;
    }
    (void)memcpy(d->tx_buf, tx, len);
    (void)memset(&t, 0, sizeof(t));
    t.length = len * 8u; /* bits */
    t.tx_buffer = d->tx_buf;
    t.rx_buffer = d->rx_buf;
    /* software NCS: the bus stays ours from NCS low to NCS high (shared bus) */
    err = spi_device_acquire_bus(d->spi, portMAX_DELAY);
    if (err != ESP_OK) {
        return L9963E_ERR_PORT;
    }
    (void)gpio_set_level((gpio_num_t)d->cfg.pin_cs, 0u);
    esp_rom_delay_us(d->cfg.cs_lead_us);
    /* polling: no ISR/task switch per frame */
    err = spi_device_polling_transmit(d->spi, &t);
    esp_rom_delay_us(d->cfg.cs_lag_us);
    (void)gpio_set_level((gpio_num_t)d->cfg.pin_cs, 1u);
    spi_device_release_bus(d->spi);
    if (err != ESP_OK) {
        return L9963E_ERR_PORT;
    }
    if (rx != NULL) {
        (void)memcpy(rx, d->rx_buf, len);
    }
    return L9963E_OK;
}

static uint32_t esp32_time_us(void *ctx)
{
    (void)ctx;
    return (uint32_t)esp_timer_get_time(); /* 64-bit us since boot; the library expects 2^32 wrap */
}

static void esp32_delay_us(void *ctx, uint32_t us)
{
    const uint32_t tick_us = 1000u * portTICK_PERIOD_MS;
    (void)ctx;
    if ((us >= 2u * tick_us) && (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING)) {
        /* long waits (start-up, conversions) give the CPU to other tasks and the idle task
         * (watchdog). Rounded down: the library measures with time_us() and waits the rest. */
        vTaskDelay((TickType_t)((us / tick_us) - 1u));
    } else {
        esp_rom_delay_us(us);
    }
}

static int pin_gpio(const l9963e_esp32_t *d, l9963e_pin_t pin)
{
    switch (pin) {
    case L9963E_PIN_TXEN: return d->cfg.pin_txen;
    case L9963E_PIN_ISOFREQ: return d->cfg.pin_isofreq;
    case L9963E_PIN_TXAMP: return d->cfg.pin_txamp;
    case L9963E_PIN_DIS: return d->cfg.pin_dis;
    case L9963E_PIN_BNE: return d->cfg.pin_bne;
    case L9963E_PIN_FAULT: return d->cfg.pin_fault;
    default: return L9963E_ESP32_PIN_HARDWIRED;
    }
}

static void esp32_pin_write(void *ctx, l9963e_pin_t pin, bool level)
{
    const l9963e_esp32_t *d = (const l9963e_esp32_t *)ctx;
    const int gpio = pin_gpio(d, pin);
    if (d->ready && (gpio >= 0) && (pin != L9963E_PIN_BNE) && (pin != L9963E_PIN_FAULT)) {
        (void)gpio_set_level((gpio_num_t)gpio, level ? 1u : 0u);
    }
}

static bool esp32_pin_read(void *ctx, l9963e_pin_t pin)
{
    const l9963e_esp32_t *d = (const l9963e_esp32_t *)ctx;
    const int gpio = pin_gpio(d, pin);
    bool level;
    if (!d->ready || (gpio < 0)) {
        return false;
    }
    level = gpio_get_level((gpio_num_t)gpio) != 0;
    if ((pin == L9963E_PIN_FAULT) && d->cfg.fault_active_low) {
        level = !level;
    }
    return level;
}

static void esp32_lock(void *ctx)
{
    l9963e_esp32_t *d = (l9963e_esp32_t *)ctx;
    (void)xSemaphoreTakeRecursive((SemaphoreHandle_t)d->mutex, portMAX_DELAY);
}

static void esp32_unlock(void *ctx)
{
    l9963e_esp32_t *d = (l9963e_esp32_t *)ctx;
    (void)xSemaphoreGiveRecursive((SemaphoreHandle_t)d->mutex);
}

static void esp32_log(void *ctx, l9963e_log_level_t level, const char *msg)
{
    const l9963e_esp32_t *d = (const l9963e_esp32_t *)ctx;
    if ((int)level > d->cfg.log_level) {
        return;
    }
    switch (level) {
    case L9963E_LOG_ERROR: ESP_LOGE(TAG, "%s", msg); break;
    case L9963E_LOG_WARN: ESP_LOGW(TAG, "%s", msg); break;
    case L9963E_LOG_INFO: ESP_LOGI(TAG, "%s", msg); break;
    default: ESP_LOGD(TAG, "%s", msg); break;
    }
}

/* ---- set-up --------------------------------------------------------------------------- */

void l9963e_esp32_cfg_default(l9963e_esp32_cfg_t *cfg)
{
    if (cfg == NULL) {
        return;
    }
    (void)memset(cfg, 0, sizeof(*cfg));
    cfg->spi_host = L9963E_ESP32_DEFAULT_HOST;
    cfg->pin_sck = L9963E_ESP32_PIN_HARDWIRED;
    cfg->pin_mosi = L9963E_ESP32_PIN_HARDWIRED;
    cfg->pin_miso = L9963E_ESP32_PIN_HARDWIRED;
    cfg->pin_cs = L9963E_ESP32_PIN_HARDWIRED;
    cfg->clock_hz = 2000000u;
    cfg->cs_lead_us = 2u;
    cfg->cs_lag_us = 2u;
    cfg->bus_shared = false;
    cfg->max_frames_per_xfer = 20u;
    cfg->pin_txen = L9963E_ESP32_PIN_HARDWIRED;
    cfg->pin_bne = L9963E_ESP32_PIN_HARDWIRED;
    cfg->pin_isofreq = L9963E_ESP32_PIN_HARDWIRED;
    cfg->pin_txamp = L9963E_ESP32_PIN_HARDWIRED;
    cfg->pin_dis = L9963E_ESP32_PIN_HARDWIRED;
    cfg->pin_fault = L9963E_ESP32_PIN_HARDWIRED;
    cfg->fault_active_low = false;
    cfg->inputs_pulldown = false;
    cfg->phy = L9963E_PHY_L9963T;
    cfg->pin_setup_ns = 0u;
    cfg->thread_safe = false;
    cfg->log_level = (int)L9963E_LOG_WARN;
}

static bool out_ok(int gpio)
{
    return (gpio == L9963E_ESP32_PIN_HARDWIRED) || GPIO_IS_VALID_OUTPUT_GPIO(gpio);
}

static bool in_ok(int gpio)
{
    return (gpio == L9963E_ESP32_PIN_HARDWIRED) || GPIO_IS_VALID_GPIO(gpio);
}

static esp_err_t config_output(int gpio, bool level)
{
    gpio_config_t io;
    esp_err_t err;
    if (gpio < 0) {
        return ESP_OK;
    }
    /* set the level first so the pin never glitches to the wrong state */
    (void)gpio_set_level((gpio_num_t)gpio, level ? 1u : 0u);
    (void)memset(&io, 0, sizeof(io));
    io.pin_bit_mask = 1ULL << (unsigned)gpio;
    io.mode = GPIO_MODE_OUTPUT;
    io.pull_up_en = GPIO_PULLUP_DISABLE;
    io.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io.intr_type = GPIO_INTR_DISABLE;
    err = gpio_config(&io);
    if (err == ESP_OK) {
        err = gpio_set_level((gpio_num_t)gpio, level ? 1u : 0u);
    }
    return err;
}

static esp_err_t config_input(int gpio, bool pulldown)
{
    gpio_config_t io;
    if (gpio < 0) {
        return ESP_OK;
    }
    (void)memset(&io, 0, sizeof(io));
    io.pin_bit_mask = 1ULL << (unsigned)gpio;
    io.mode = GPIO_MODE_INPUT;
    io.pull_up_en = GPIO_PULLUP_DISABLE;
    io.pull_down_en = pulldown ? GPIO_PULLDOWN_ENABLE : GPIO_PULLDOWN_DISABLE;
    io.intr_type = GPIO_INTR_DISABLE;
    return gpio_config(&io);
}

esp_err_t l9963e_esp32_init(l9963e_esp32_t *dev, const l9963e_esp32_cfg_t *cfg)
{
    const l9963e_esp32_cfg_t *c = cfg;
    spi_device_interface_config_t devcfg;
    esp_err_t err;
    size_t len;

    if ((dev == NULL) || (cfg == NULL)) {
        return ESP_ERR_INVALID_ARG;
    }
    (void)memset(dev, 0, sizeof(*dev));
    dev->cfg = *cfg;

    if (!GPIO_IS_VALID_OUTPUT_GPIO(c->pin_sck) || !GPIO_IS_VALID_OUTPUT_GPIO(c->pin_mosi) ||
        !GPIO_IS_VALID_GPIO(c->pin_miso) || !GPIO_IS_VALID_OUTPUT_GPIO(c->pin_cs)) {
        ESP_LOGE(TAG, "SCK, MOSI, MISO and CS must be valid GPIOs");
        return ESP_ERR_INVALID_ARG;
    }
    if (!out_ok(c->pin_txen) || !out_ok(c->pin_isofreq) || !out_ok(c->pin_txamp) || !out_ok(c->pin_dis) ||
        !in_ok(c->pin_bne) || !in_ok(c->pin_fault)) {
        ESP_LOGE(TAG, "invalid GPIO for a control pin");
        return ESP_ERR_INVALID_ARG;
    }
    if ((c->pin_bne >= 0) && (c->pin_txen < 0)) {
        ESP_LOGE(TAG, "BNE needs TXEN (the library reads the answer queue with TXEN low)");
        return ESP_ERR_INVALID_ARG;
    }
    if ((c->clock_hz == 0u) || (c->max_frames_per_xfer == 0u)) {
        return ESP_ERR_INVALID_ARG;
    }

    /* ---- control pins: start-up levels of docs/porting.md ---------------------------- */
    err = config_output(c->pin_cs, true);   /* NCS idle high */
    if (err == ESP_OK) { err = config_output(c->pin_dis, false); } /* transceiver enabled */
    if (err == ESP_OK) { err = config_output(c->pin_txen, true); }     /* transmit */
    if (err == ESP_OK) { err = config_output(c->pin_isofreq, false); } /* slow */
    if (err == ESP_OK) { err = config_output(c->pin_txamp, false); }
    if (err == ESP_OK) { err = config_input(c->pin_bne, c->inputs_pulldown); }
    if (err == ESP_OK) { err = config_input(c->pin_fault, c->inputs_pulldown); }
    if (err != ESP_OK) {
        return err;
    }

    /* ---- DMA bounce buffers (word aligned, multiple of 4 bytes) ------------------------ */
    len = (size_t)c->max_frames_per_xfer * L9963E_FRAME_LEN;
    dev->buf_len = len;
    len = (len + 3u) & ~(size_t)3u;
    dev->tx_buf = (uint8_t *)heap_caps_malloc(len, MALLOC_CAP_DMA | MALLOC_CAP_8BIT);
    dev->rx_buf = (uint8_t *)heap_caps_malloc(len, MALLOC_CAP_DMA | MALLOC_CAP_8BIT);
    if ((dev->tx_buf == NULL) || (dev->rx_buf == NULL)) {
        l9963e_esp32_deinit(dev);
        return ESP_ERR_NO_MEM;
    }

    /* ---- SPI ------------------------------------------------------------------------------ */
    if (!c->bus_shared) {
        spi_bus_config_t bus;
        (void)memset(&bus, 0, sizeof(bus));
        bus.mosi_io_num = c->pin_mosi;
        bus.miso_io_num = c->pin_miso;
        bus.sclk_io_num = c->pin_sck;
        bus.quadwp_io_num = -1;
        bus.quadhd_io_num = -1;
        bus.max_transfer_sz = (int)len;
        err = spi_bus_initialize(c->spi_host, &bus, SPI_DMA_CH_AUTO);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "spi_bus_initialize failed (%s); bus used elsewhere? set bus_shared", esp_err_to_name(err));
            l9963e_esp32_deinit(dev);
            return err;
        }
        dev->bus_owned = true;
    }
    (void)memset(&devcfg, 0, sizeof(devcfg));
    devcfg.mode = 1;                 /* CPOL 0, CPHA 1 */
    devcfg.clock_speed_hz = (int)c->clock_hz;
    devcfg.spics_io_num = -1; /* NCS by software in esp32_spi_xfer (cs_lead_us / cs_lag_us) */
    devcfg.queue_size = 1;
    err = spi_bus_add_device(c->spi_host, &devcfg, &dev->spi);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "spi_bus_add_device failed (%s)", esp_err_to_name(err));
        l9963e_esp32_deinit(dev);
        return err;
    }

    if (c->thread_safe) {
        dev->mutex = (void *)xSemaphoreCreateRecursiveMutex();
        if (dev->mutex == NULL) {
            l9963e_esp32_deinit(dev);
            return ESP_ERR_NO_MEM;
        }
    }

    /* ---- the port ----------------------------------------------------------------------- */
    dev->port.ctx = dev;
    dev->port.spi_xfer = esp32_spi_xfer;
    dev->port.time_us = esp32_time_us;
    dev->port.delay_us = esp32_delay_us;
    dev->port.pin_write = esp32_pin_write;
    dev->port.pin_read = esp32_pin_read;
    dev->port.lock = c->thread_safe ? esp32_lock : NULL;
    dev->port.unlock = c->thread_safe ? esp32_unlock : NULL;
    dev->port.log = (c->log_level >= 0) ? esp32_log : NULL;
    dev->port.caps.phy = c->phy;
    dev->port.caps.has_txen = c->pin_txen >= 0;
    dev->port.caps.has_bne = c->pin_bne >= 0;
    dev->port.caps.has_isofreq = c->pin_isofreq >= 0;
    dev->port.caps.has_txamp = c->pin_txamp >= 0;
    dev->port.caps.has_dis = c->pin_dis >= 0;
    dev->port.caps.hw_inter_frame = false;
    dev->port.caps.time_res_us = 0u; /* esp_timer counts in exact microseconds */
    dev->port.caps.pin_setup_ns = c->pin_setup_ns;
    dev->ready = true;

    ESP_LOGI(TAG, "port ready: SPI%d %u Hz, TXEN %d BNE %d ISOFREQ %d TXAMP %d DIS %d FAULT %d",
             (int)c->spi_host + 1, (unsigned)c->clock_hz, c->pin_txen, c->pin_bne, c->pin_isofreq,
             c->pin_txamp, c->pin_dis, c->pin_fault);
    return ESP_OK;
}

const l9963e_port_t *l9963e_esp32_port(const l9963e_esp32_t *dev)
{
    return ((dev != NULL) && dev->ready) ? &dev->port : NULL;
}

void l9963e_esp32_deinit(l9963e_esp32_t *dev)
{
    if (dev == NULL) {
        return;
    }
    dev->ready = false;
    if (dev->spi != NULL) {
        (void)spi_bus_remove_device(dev->spi);
        dev->spi = NULL;
    }
    if (dev->bus_owned) {
        (void)spi_bus_free(dev->cfg.spi_host);
        dev->bus_owned = false;
    }
    if (dev->mutex != NULL) {
        vSemaphoreDelete((SemaphoreHandle_t)dev->mutex);
        dev->mutex = NULL;
    }
    heap_caps_free(dev->tx_buf);
    heap_caps_free(dev->rx_buf);
    dev->tx_buf = NULL;
    dev->rx_buf = NULL;
}

bool l9963e_esp32_fault_active(const l9963e_esp32_t *dev)
{
    return (dev != NULL) && esp32_pin_read((void *)dev, L9963E_PIN_FAULT);
}
