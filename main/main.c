#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include <limits.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "esp_err.h"

/* ---------- Config ---------- */
#define TEST_MODE       0           // 1 = inject 15, 25, 35 C instead of reading the sensor
#define DHT_IS_11       1           // 1 = DHT11, 0 = DHT22
#define PIN_DHT         GPIO_NUM_2  // SIG on pad D0 (same pin as the working Arduino sketch)
#define DHT_START_US    20000       // start pulse: 20 ms works for DHT11 and DHT22
#define PIN_SDA         8
#define PIN_SCL         9
#define OLED_ADDR       0x3C
#define OLED_W          128
#define OLED_H          32
#define PERIOD_MS       2000
#define COLD_LIMIT_X10  200         // below 20.0 C -> Cold
#define HOT_LIMIT_X10   300         // above 30.0 C -> Hot
#define PRIO_SENSOR     4
#define PRIO_VERDICT    5

#if TEST_MODE
static const float test_values[] = {15.0f, 25.0f, 35.0f};
#endif

/* ---------- OLED (SSD1306 128x32) ---------- */
static i2c_master_dev_handle_t oled;
static uint8_t fb[OLED_W * OLED_H / 8];
static uint8_t tx[1 + OLED_W * OLED_H / 8];

typedef struct { char c; uint8_t d[5]; } glyph_t;
static const glyph_t FONT[] = {
    {' ',{0x00,0x00,0x00,0x00,0x00}}, {'-',{0x08,0x08,0x08,0x08,0x08}},
    {'.',{0x00,0x60,0x60,0x00,0x00}}, {':',{0x00,0x36,0x36,0x00,0x00}},
    {'0',{0x3E,0x51,0x49,0x45,0x3E}}, {'1',{0x00,0x42,0x7F,0x40,0x00}},
    {'2',{0x42,0x61,0x51,0x49,0x46}}, {'3',{0x21,0x41,0x45,0x4B,0x31}},
    {'4',{0x18,0x14,0x12,0x7F,0x10}}, {'5',{0x27,0x45,0x45,0x45,0x39}},
    {'6',{0x3C,0x4A,0x49,0x49,0x30}}, {'7',{0x01,0x71,0x09,0x05,0x03}},
    {'8',{0x36,0x49,0x49,0x49,0x36}}, {'9',{0x06,0x49,0x49,0x29,0x1E}},
    {'C',{0x3E,0x41,0x41,0x41,0x22}}, {'E',{0x7F,0x49,0x49,0x49,0x41}},
    {'H',{0x7F,0x08,0x08,0x08,0x7F}}, {'I',{0x00,0x41,0x7F,0x41,0x00}},
    {'R',{0x7F,0x09,0x19,0x29,0x46}}, {'T',{0x01,0x01,0x7F,0x01,0x01}},
    {'a',{0x20,0x54,0x54,0x54,0x78}}, {'b',{0x7F,0x48,0x44,0x44,0x38}},
    {'d',{0x38,0x44,0x44,0x48,0x7F}}, {'e',{0x38,0x54,0x54,0x54,0x18}},
    {'f',{0x08,0x7E,0x09,0x01,0x02}}, {'i',{0x00,0x44,0x7D,0x40,0x00}},
    {'l',{0x00,0x41,0x7F,0x40,0x00}}, {'m',{0x7C,0x04,0x18,0x04,0x78}},
    {'o',{0x38,0x44,0x44,0x44,0x38}}, {'p',{0x7C,0x14,0x14,0x14,0x08}},
    {'r',{0x7C,0x08,0x04,0x04,0x08}}, {'s',{0x48,0x54,0x54,0x54,0x20}},
    {'t',{0x04,0x3F,0x44,0x40,0x20}},
};

static const uint8_t *glyph_lookup(char c) {
    for (size_t i = 0; i < sizeof(FONT) / sizeof(FONT[0]); i++)
        if (FONT[i].c == c) return FONT[i].d;
    return FONT[0].d;
}

static void oled_init(i2c_master_bus_handle_t bus) {
    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = OLED_ADDR,
        .scl_speed_hz    = 400000,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus, &dev_cfg, &oled));

    static const uint8_t init_seq[] = {
        0x00,
        0xAE, 0xD5, 0x80, 0xA8, 0x1F, 0xD3, 0x00, 0x40,
        0x8D, 0x14, 0x20, 0x00, 0xA1, 0xC8, 0xDA, 0x02,
        0x81, 0x8F, 0xD9, 0xF1, 0xDB, 0x40, 0xA4, 0xA6,
        0x2E,
        0x21, 0x00, OLED_W - 1,            // column window, set once
        0x22, 0x00, (OLED_H / 8) - 1,      // page window, set once
        0xAF,
    };
    ESP_ERROR_CHECK(i2c_master_transmit(oled, init_seq, sizeof(init_seq), 100));
}

static void oled_flush(void) {
    tx[0] = 0x40;
    memcpy(&tx[1], fb, sizeof(fb));
    i2c_master_transmit(oled, tx, sizeof(tx), 100);
}

static void fb_pixel(int x, int y) {
    if (x < 0 || x >= OLED_W || y < 0 || y >= OLED_H) return;
    fb[x + (y / 8) * OLED_W] |= (1 << (y % 8));
}

// 5x7 font, stretched 2x vertically so two lines fit and stay readable.
static void draw_char(int x, int y, char c) {
    const uint8_t *g = glyph_lookup(c);
    for (int col = 0; col < 5; col++)
        for (int row = 0; row < 7; row++)
            if (g[col] & (1 << row)) {
                fb_pixel(x + col, y + row * 2);
                fb_pixel(x + col, y + row * 2 + 1);
            }
}

// line 0 = top half (pages 0-1), line 1 = bottom half (pages 2-3).
// Caller must hold oled_mtx.
static void oled_line(int line, const char *text) {
    memset(&fb[line * 256], 0, 256);
    int y = line * 16 + 1;
    int x = 0;
    for (const char *p = text; *p && x < OLED_W - 5; p++, x += 6)
        draw_char(x, y, *p);
    oled_flush();
}

/* ---------- DHT11 / DHT22 (one-wire, bit-banged) ---------- */
#if !TEST_MODE
#define DHT_OK         0
#define DHT_ERR_IDLE   1    // line low before start: short, wrong pin, or no pull-up
#define DHT_ERR_RESP   2    // sensor did not answer the start signal
#define DHT_ERR_BIT    3    // timeout while reading data bits
#define DHT_ERR_SUM    4    // checksum mismatch

static portMUX_TYPE dht_mux = portMUX_INITIALIZER_UNLOCKED;
static uint8_t dht_raw[5];
static int     dht_bit;     // bit index where a timeout happened
static int     dht_stage;   // response stage where it failed (1, 2 or 3)

// Wait until pin == level. Returns elapsed us, or -1 on timeout.
static int wait_level(int level, int timeout_us) {
    int64_t start = esp_timer_get_time();
    while (gpio_get_level(PIN_DHT) != level) {
        if (esp_timer_get_time() - start > timeout_us) return -1;
    }
    return (int)(esp_timer_get_time() - start);
}

static const char *dht_err_str(int err) {
    switch (err) {
        case DHT_ERR_IDLE: return "line stuck low before start (check wiring, SIG pin, pull-up)";
        case DHT_ERR_RESP: return "no response from sensor (check VCC, GND, SIG wire, pin)";
        case DHT_ERR_BIT:  return "timeout while reading bits";
        case DHT_ERR_SUM:  return "checksum mismatch";
        default:           return "ok";
    }
}

// Returns DHT_OK or an error code. x10 = tenths of a degree C (253 = 25.3 C).
static int dht_read(int *x10) {
    uint8_t d[5] = {0};
    int err = DHT_OK;

    gpio_set_level(PIN_DHT, 1);                  // make sure the line is released
    esp_rom_delay_us(200);
    if (gpio_get_level(PIN_DHT) == 0) return DHT_ERR_IDLE;

    gpio_set_level(PIN_DHT, 0);                  // start signal: pull low
    esp_rom_delay_us(DHT_START_US);

    portENTER_CRITICAL(&dht_mux);
    gpio_set_level(PIN_DHT, 1);                  // release the line
    esp_rom_delay_us(20);
    dht_stage = 1;
    if (wait_level(0, 200) < 0) err = DHT_ERR_RESP;          // sensor pulls low (~80 us)
    if (err == DHT_OK) { dht_stage = 2; if (wait_level(1, 200) < 0) err = DHT_ERR_RESP; }   // then high (~80 us)
    if (err == DHT_OK) { dht_stage = 3; if (wait_level(0, 200) < 0) err = DHT_ERR_RESP; }   // then low: first bit
    for (int i = 0; err == DHT_OK && i < 40; i++) {
        if (wait_level(1, 120) < 0) { err = DHT_ERR_BIT; dht_bit = i; break; }  // end of 50 us low
        int high_us = wait_level(0, 150);                                       // ~27 us = 0, ~70 us = 1
        if (high_us < 0) { err = DHT_ERR_BIT; dht_bit = i; break; }
        d[i / 8] <<= 1;
        if (high_us > 40) d[i / 8] |= 1;
    }
    portEXIT_CRITICAL(&dht_mux);
    gpio_set_level(PIN_DHT, 1);

    if (err != DHT_OK) return err;

    memcpy(dht_raw, d, sizeof(d));
    if (((d[0] + d[1] + d[2] + d[3]) & 0xFF) != d[4]) return DHT_ERR_SUM;

#if DHT_IS_11
    // DHT11: byte 2 = integer degrees, byte 3 = tenths (usually 0)
    int t = d[2] * 10 + (d[3] & 0x0F);
    *x10 = (d[3] & 0x80) ? -t : t;
#else
    // DHT22: bytes 2-3 = temperature x 10, sign in bit 15
    int raw = ((d[2] & 0x7F) << 8) | d[3];
    *x10 = (d[2] & 0x80) ? -raw : raw;
#endif
    return DHT_OK;
}
#endif

/* ---------- Tasks ---------- */
static SemaphoreHandle_t oled_mtx;       // protects frame buffer + I2C bus
static TaskHandle_t      verdict_handle; // target of the task notification

static inline long long now_ms(void) { return esp_timer_get_time() / 1000; }

// Task 1: measure, show on line 1, release mutex, notify Task 2.
static void sensor_task(void *pv) {
#if TEST_MODE
    int idx = 0;
#endif
    vTaskDelay(pdMS_TO_TICKS(PERIOD_MS));            // sensor warm-up
    TickType_t last = xTaskGetTickCount();

    while (1) {
        int x10 = 0;
        bool ok;
#if TEST_MODE
        x10 = (int)lroundf(test_values[idx] * 10.0f);
        idx = (idx + 1) % 3;
        ok = true;
#else
        int err = dht_read(&x10);
        if (err != DHT_OK) {                         // retry once
            printf("[%6lld ms] Task 1: DHT error %d: %s", now_ms(), err, dht_err_str(err));
            if (err == DHT_ERR_RESP) printf(" (stage %d)", dht_stage);
            if (err == DHT_ERR_BIT)  printf(" (bit %d)", dht_bit);
            if (err == DHT_ERR_SUM)  printf(" (raw %02X %02X %02X %02X %02X)",
                                            dht_raw[0], dht_raw[1], dht_raw[2], dht_raw[3], dht_raw[4]);
            printf("\n");
            vTaskDelay(pdMS_TO_TICKS(100));
            err = dht_read(&x10);
        }
        ok = (err == DHT_OK);
#endif
        char text[24];
        if (ok) snprintf(text, sizeof(text), "Temp: %.1f C", x10 / 10.0f);
        else    snprintf(text, sizeof(text), "Temp: ERR");

        xSemaphoreTake(oled_mtx, portMAX_DELAY);     // take OLED mutex
        oled_line(0, text);                          // line 1
        xSemaphoreGive(oled_mtx);                    // release OLED mutex

        if (ok) {
            printf("[%6lld ms] Task 1: temp = %.1f C -> line 1 shown, Task 2 notified\n",
                   now_ms(), x10 / 10.0f);
            xTaskNotify(verdict_handle, (uint32_t)x10, eSetValueWithOverwrite);
        } else {
            printf("[%6lld ms] Task 1: sensor read failed\n", now_ms());
        }
        vTaskDelayUntil(&last, pdMS_TO_TICKS(PERIOD_MS));   // every 2 s
    }
}

// Task 2: wait for notification, show verdict on line 2.
static void verdict_task(void *pv) {
    uint32_t value;
    while (1) {
        xTaskNotifyWait(0, ULONG_MAX, &value, portMAX_DELAY);   // Blocked until notified
        int x10 = (int32_t)value;

        const char *verdict = (x10 < COLD_LIMIT_X10)  ? "It is Cold"
                            : (x10 <= HOT_LIMIT_X10)  ? "It is Comfortable"
                                                      : "It is Hot";

        xSemaphoreTake(oled_mtx, portMAX_DELAY);     // take OLED mutex
        oled_line(1, verdict);                       // line 2
        xSemaphoreGive(oled_mtx);                    // release OLED mutex

        printf("[%6lld ms] Task 2: got %.1f C -> line 2: %s\n",
               now_ms(), x10 / 10.0f, verdict);
    }
}

void app_main(void) {
#if !TEST_MODE
    gpio_config_t io = {
        .pin_bit_mask = 1ULL << PIN_DHT,
        .mode         = GPIO_MODE_INPUT_OUTPUT_OD,   // open drain, line idles high
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    gpio_config(&io);
    gpio_set_level(PIN_DHT, 1);
#endif

    i2c_master_bus_config_t bc = {
        .clk_source        = I2C_CLK_SRC_DEFAULT,
        .i2c_port          = I2C_NUM_0,
        .sda_io_num        = PIN_SDA,
        .scl_io_num        = PIN_SCL,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    i2c_master_bus_handle_t bus;
    ESP_ERROR_CHECK(i2c_new_master_bus(&bc, &bus));
    oled_init(bus);
    memset(fb, 0, sizeof(fb));
    oled_flush();

    oled_mtx = xSemaphoreCreateMutex();
    printf("Climate guard started, TEST_MODE=%d, DHT%s on GPIO%d\n",
           TEST_MODE, DHT_IS_11 ? "11" : "22", (int)PIN_DHT);

    // Task 2 first so its handle exists before Task 1 sends a notification.
    xTaskCreate(verdict_task, "Verdict", 4096, NULL, PRIO_VERDICT, &verdict_handle);
    xTaskCreate(sensor_task,  "Sensor",  4096, NULL, PRIO_SENSOR,  NULL);
}