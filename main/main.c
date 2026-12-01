#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/spi_master.h"
#include "esp_log.h"
#include "esp_err.h"

#define LINK_HOST       SPI2_HOST
#define PIN_SCLK        GPIO_NUM_12
#define PIN_MOSI        GPIO_NUM_11
#define PIN_MISO        GPIO_NUM_13
#define PIN_CS          GPIO_NUM_10
#define LINK_CLOCK_HZ   (1 * 1000 * 1000)
#define POLL_MS         1000
#define STATS_EVERY     10

#define FRAME_LEN       11
#define FRAME_MAGIC     0xA5
#define ST_RTC_OK       0x01
#define ST_CLOCK_HALT   0x02

static const char *TAG = "master";
static const char *const WDAY[] = { "Sun", "Mon", "Tue", "Wed", "Thu", "Fri", "Sat" };

static spi_device_handle_t s_dev;

static uint8_t crc8(const uint8_t *d, size_t n)
{
    uint8_t crc = 0;
    while (n--) {
        crc ^= *d++;
        for (int i = 0; i < 8; i++) {
            crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
        }
    }
    return crc;
}

static uint8_t weekday(uint16_t y, uint8_t m, uint8_t d)
{
    static const uint8_t k[] = { 0, 3, 2, 5, 0, 3, 5, 1, 4, 6, 2, 4 };
    if (m < 3) y--;
    return (uint8_t)((y + y / 4 - y / 100 + y / 400 + k[m - 1] + d) % 7);
}

static void link_init(void)
{
    spi_bus_config_t bus = {
        .sclk_io_num = PIN_SCLK, .mosi_io_num = PIN_MOSI, .miso_io_num = PIN_MISO,
        .quadwp_io_num = -1, .quadhd_io_num = -1, .max_transfer_sz = FRAME_LEN,
    };
    ESP_ERROR_CHECK(spi_bus_initialize(LINK_HOST, &bus, SPI_DMA_CH_AUTO));

    spi_device_interface_config_t dev = {
        .clock_speed_hz = LINK_CLOCK_HZ,
        .mode = 0,
        .spics_io_num = PIN_CS,
        .queue_size = 1,
        .cs_ena_pretrans = 2,       /* запас slave між падінням CS і першим тактом */
        .cs_ena_posttrans = 2,
    };
    ESP_ERROR_CHECK(spi_bus_add_device(LINK_HOST, &dev, &s_dev));
}

/* Повертає true, якщо кадр цілий */
static bool link_read(uint8_t f[FRAME_LEN])
{
    uint8_t tx[FRAME_LEN] = { 0 };
    spi_transaction_t t = { .length = FRAME_LEN * 8, .tx_buffer = tx, .rx_buffer = f };
    if (spi_device_polling_transmit(s_dev, &t) != ESP_OK) {
        return false;
    }
    return f[0] == FRAME_MAGIC && crc8(f, FRAME_LEN - 1) == f[FRAME_LEN - 1];
}

static void master_task(void *arg)
{
    uint32_t ok = 0, bad = 0;
    TickType_t last = xTaskGetTickCount();

    while (1) {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(POLL_MS));

        uint8_t f[FRAME_LEN];
        if (!link_read(f)) {
            bad++;
            ESP_LOGW(TAG, "битий кадр: %02X %02X %02X ... %02X", f[0], f[1], f[2], f[FRAME_LEN - 1]);
        } else if (!(f[2] & ST_RTC_OK)) {
            ok++;
            ESP_LOGW(TAG, "slave на зв'язку (seq %u), але DS1307 не відповідає", f[1]);
        } else {
            ok++;
            uint16_t year = (uint16_t)(2000 + f[9]);
            ESP_LOGI(TAG, "%04u-%02u-%02u %s %02u:%02u:%02u  seq %3u%s",
                     year, f[8], f[7], WDAY[weekday(year, f[8], f[7])],
                     f[5], f[4], f[3], f[1],
                     (f[2] & ST_CLOCK_HALT) ? "  [годинник зупинено]" : "");
        }

        if ((ok + bad) % STATS_EVERY == 0) {
            ESP_LOGI(TAG, "статистика: %lu цілих, %lu битих", (unsigned long)ok, (unsigned long)bad);
        }
    }
}

void app_main(void)
{
    link_init();
    ESP_LOGI(TAG, "SPI2 %d кГц mode 0, SCLK %d MOSI %d MISO %d CS %d",
             LINK_CLOCK_HZ / 1000, PIN_SCLK, PIN_MOSI, PIN_MISO, PIN_CS);
    xTaskCreate(master_task, "master_task", 4096, NULL, 5, NULL);
}