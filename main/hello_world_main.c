/*
 * FreeRTOS Multi-Sensor Station - Stage 4 (LDR + gas + LED alert)
 * ESP32 + ESP-IDF v6.1.1 (Wokwi simulator)
 *
 *  sensor_task  : DHT22 (GPIO4) + MPU6050 (I2C) + LDR (GPIO34) + gas pot (GPIO35)
 *                 --> display_queue + mqtt_queue, alert ho to ALERT_BIT set
 *  alert_task   : ALERT_BIT set ho to LED (GPIO2) blink
 *  display_task : display_queue --> serial + SSD1306 OLED (I2C)
 *  wifi_task    : Wi-Fi connect / reconnect, status event group mein
 *  mqtt_task    : Wi-Fi ka wait, MQTT client start, mqtt_queue --> JSON publish
 *
 *  i2c_mutex    : MPU6050 aur OLED ek hi I2C bus (SDA 21, SCL 22) share karte hain
 *  net_events   : event group, bits = WIFI_CONNECTED_BIT, MQTT_CONNECTED_BIT, ALERT_BIT
 */

#include <stdio.h>
#include <string.h>
#include <stdbool.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "esp_log.h"
#include "freertos/event_groups.h"
#include "esp_wifi.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "nvs_flash.h"
#include "mqtt_client.h"
#include "esp_adc/adc_oneshot.h"

static const char *TAG = "station";

/* ------------------------------------------------------------------ */
/* Pins aur addresses                                                  */
/* ------------------------------------------------------------------ */
#define DHT_GPIO        GPIO_NUM_4
#define I2C_SDA_GPIO    GPIO_NUM_21
#define I2C_SCL_GPIO    GPIO_NUM_22
#define I2C_FREQ_HZ     400000
#define OLED_ADDR       0x3C
#define MPU_ADDR        0x68
#define I2C_TIMEOUT_MS  100

/* Analog sensors: sirf ADC1 pins (ADC2 Wi-Fi ke saath kaam nahi karta) */
#define LDR_ADC_CHANNEL  ADC_CHANNEL_6    /* GPIO34 */
#define GAS_ADC_CHANNEL  ADC_CHANNEL_7    /* GPIO35 */
#define LED_GPIO         GPIO_NUM_2

/* Alert thresholds */
#define GAS_ALERT_PPM    600.0f
#define TEMP_ALERT_C     35.0f

#define SENSOR_PERIOD_MS 2000   /* DHT22 ko 2 sec se jaldi nahi parhna chahiye */

/* Wokwi ka simulated Wi-Fi (open network, channel 6) */
#define WIFI_SSID       "Wokwi-GUEST"
#define WIFI_PASS       ""
#define WIFI_CHANNEL    6

/* Public test broker: koi bhi parh sakta hai, is liye topic random hai
 * aur is mein koi personal info nahi. */
#define MQTT_BROKER_URI "mqtt://broker.hivemq.com:1883"
#define MQTT_TOPIC      "st-3x6fhxa34a/station/data"
#define MQTT_STATUS     "st-3x6fhxa34a/station/status"

/* Event group bits */
#define WIFI_CONNECTED_BIT  BIT0
#define MQTT_CONNECTED_BIT  BIT1
#define ALERT_BIT           BIT2

/* ------------------------------------------------------------------ */
/* Queue mein jaane wala data                                          */
/* ------------------------------------------------------------------ */
typedef struct {
    float temperature;   /* C   */
    float humidity;      /* %   */
    float ax, ay, az;    /* g   */
    float lux;           /* light, LDR se */
    float gas_ppm;       /* simulated gas (potentiometer) */
    bool  dht_ok;
    bool  mpu_ok;
    bool  adc_ok;
    bool  alert;
} sensor_data_t;

static QueueHandle_t      display_queue;   /* sensor_task --> display_task */
static QueueHandle_t      mqtt_queue;      /* sensor_task --> mqtt_task    */
static EventGroupHandle_t net_events;      /* Wi-Fi / MQTT status flags    */
static esp_mqtt_client_handle_t mqtt_client;
static adc_oneshot_unit_handle_t adc1;
static SemaphoreHandle_t i2c_mutex;

static i2c_master_bus_handle_t i2c_bus;
static i2c_master_dev_handle_t oled_dev;
static i2c_master_dev_handle_t mpu_dev;

/* ================================================================== */
/* DHT22 driver (bit-banged, open-drain GPIO)                          */
/* ================================================================== */
static portMUX_TYPE dht_mux = portMUX_INITIALIZER_UNLOCKED;

/* Jab tak pin 'level' par rahe, wait karo. Kitne us wait kiya woh return
 * karta hai, timeout par -1. */
static int dht_wait_while(int level, int timeout_us)
{
    int64_t start = esp_timer_get_time();
    while (gpio_get_level(DHT_GPIO) == level) {
        if ((esp_timer_get_time() - start) > timeout_us) {
            return -1;
        }
    }
    return (int)(esp_timer_get_time() - start);
}

static void dht_init(void)
{
    gpio_config_t cfg = {
        .pin_bit_mask = 1ULL << DHT_GPIO,
        .mode = GPIO_MODE_INPUT_OUTPUT_OD,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&cfg);
    gpio_set_level(DHT_GPIO, 1);
}

static bool dht_read(float *temperature, float *humidity)
{
    uint8_t data[5] = {0};
    bool ok = true;

    /* Start signal: 1.2 ms LOW, phir line chhor do */
    gpio_set_level(DHT_GPIO, 0);
    esp_rom_delay_us(1200);

    /* Timing-critical hissa: interrupts band, taa ke koi bit miss na ho */
    portENTER_CRITICAL(&dht_mux);
    gpio_set_level(DHT_GPIO, 1);
    esp_rom_delay_us(30);

    /* Sensor ka response: ~80us LOW, ~80us HIGH */
    if (dht_wait_while(1, 100) < 0 ||
        dht_wait_while(0, 100) < 0 ||
        dht_wait_while(1, 100) < 0) {
        ok = false;
    }

    /* 40 bits: har bit ~50us LOW, phir HIGH (26us = 0, 70us = 1) */
    for (int i = 0; ok && i < 40; i++) {
        if (dht_wait_while(0, 80) < 0) {
            ok = false;
            break;
        }
        int high_us = dht_wait_while(1, 100);
        if (high_us < 0) {
            ok = false;
            break;
        }
        data[i / 8] <<= 1;
        if (high_us > 40) {
            data[i / 8] |= 1;
        }
    }
    portEXIT_CRITICAL(&dht_mux);

    if (!ok) {
        return false;
    }
    if ((uint8_t)(data[0] + data[1] + data[2] + data[3]) != data[4]) {
        return false;   /* checksum galat */
    }

    *humidity = ((data[0] << 8) | data[1]) / 10.0f;
    int16_t raw_t = ((data[2] & 0x7F) << 8) | data[3];
    if (data[2] & 0x80) {
        raw_t = -raw_t;
    }
    *temperature = raw_t / 10.0f;
    return true;
}

/* ================================================================== */
/* I2C bus (naya i2c_master driver)                                    */
/* ================================================================== */
static void i2c_bus_init(void)
{
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = -1,                      /* driver khud free port chune */
        .sda_io_num = I2C_SDA_GPIO,
        .scl_io_num = I2C_SCL_GPIO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &i2c_bus));

    i2c_device_config_t oled_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = OLED_ADDR,
        .scl_speed_hz = I2C_FREQ_HZ,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(i2c_bus, &oled_cfg, &oled_dev));

    i2c_device_config_t mpu_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = MPU_ADDR,
        .scl_speed_hz = I2C_FREQ_HZ,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(i2c_bus, &mpu_cfg, &mpu_dev));
}

/* ================================================================== */
/* MPU6050                                                             */
/* ================================================================== */
#define MPU_REG_PWR_MGMT_1   0x6B
#define MPU_REG_ACCEL_XOUT_H 0x3B
#define MPU_REG_WHO_AM_I     0x75

/* Note: yeh functions mutex khud nahi lete, caller leta hai */
static bool mpu_init(void)
{
    uint8_t who = 0;
    uint8_t reg = MPU_REG_WHO_AM_I;
    if (i2c_master_transmit_receive(mpu_dev, &reg, 1, &who, 1, I2C_TIMEOUT_MS) != ESP_OK) {
        return false;
    }
    ESP_LOGI(TAG, "MPU6050 WHO_AM_I = 0x%02X", who);

    uint8_t wake[2] = {MPU_REG_PWR_MGMT_1, 0x00};   /* sleep mode se jagao */
    return i2c_master_transmit(mpu_dev, wake, sizeof(wake), I2C_TIMEOUT_MS) == ESP_OK;
}

static bool mpu_read_accel(float *ax, float *ay, float *az)
{
    uint8_t reg = MPU_REG_ACCEL_XOUT_H;
    uint8_t raw[6];
    if (i2c_master_transmit_receive(mpu_dev, &reg, 1, raw, sizeof(raw), I2C_TIMEOUT_MS) != ESP_OK) {
        return false;
    }
    int16_t x = (int16_t)((raw[0] << 8) | raw[1]);
    int16_t y = (int16_t)((raw[2] << 8) | raw[3]);
    int16_t z = (int16_t)((raw[4] << 8) | raw[5]);
    *ax = x / 16384.0f;      /* +-2g range: 16384 LSB per g */
    *ay = y / 16384.0f;
    *az = z / 16384.0f;
    return true;
}

/* ================================================================== */
/* SSD1306 OLED (128x64) + chhota 5x7 font                             */
/* ================================================================== */
#define OLED_W 128
#define OLED_H 64
static uint8_t oled_buf[OLED_W * OLED_H / 8];

/* ASCII 0x20 (space) se 0x7E (~) tak, har character 5 columns */
static const uint8_t font5x7[][5] = {
    {0x00,0x00,0x00,0x00,0x00}, {0x00,0x00,0x5F,0x00,0x00}, {0x00,0x07,0x00,0x07,0x00}, {0x14,0x7F,0x14,0x7F,0x14}, /*  !"# */
    {0x24,0x2A,0x7F,0x2A,0x12}, {0x23,0x13,0x08,0x64,0x62}, {0x36,0x49,0x55,0x22,0x50}, {0x00,0x05,0x03,0x00,0x00}, /* $%&' */
    {0x00,0x1C,0x22,0x41,0x00}, {0x00,0x41,0x22,0x1C,0x00}, {0x08,0x2A,0x1C,0x2A,0x08}, {0x08,0x08,0x3E,0x08,0x08}, /* ()*+ */
    {0x00,0x50,0x30,0x00,0x00}, {0x08,0x08,0x08,0x08,0x08}, {0x00,0x60,0x60,0x00,0x00}, {0x20,0x10,0x08,0x04,0x02}, /* ,-./ */
    {0x3E,0x51,0x49,0x45,0x3E}, {0x00,0x42,0x7F,0x40,0x00}, {0x42,0x61,0x51,0x49,0x46}, {0x21,0x41,0x45,0x4B,0x31}, /* 0123 */
    {0x18,0x14,0x12,0x7F,0x10}, {0x27,0x45,0x45,0x45,0x39}, {0x3C,0x4A,0x49,0x49,0x30}, {0x01,0x71,0x09,0x05,0x03}, /* 4567 */
    {0x36,0x49,0x49,0x49,0x36}, {0x06,0x49,0x49,0x29,0x1E}, {0x00,0x36,0x36,0x00,0x00}, {0x00,0x56,0x36,0x00,0x00}, /* 89:; */
    {0x00,0x08,0x14,0x22,0x41}, {0x14,0x14,0x14,0x14,0x14}, {0x41,0x22,0x14,0x08,0x00}, {0x02,0x01,0x51,0x09,0x06}, /* <=>? */
    {0x32,0x49,0x79,0x41,0x3E}, {0x7E,0x11,0x11,0x11,0x7E}, {0x7F,0x49,0x49,0x49,0x36}, {0x3E,0x41,0x41,0x41,0x22}, /* @ABC */
    {0x7F,0x41,0x41,0x22,0x1C}, {0x7F,0x49,0x49,0x49,0x41}, {0x7F,0x09,0x09,0x01,0x01}, {0x3E,0x41,0x41,0x51,0x32}, /* DEFG */
    {0x7F,0x08,0x08,0x08,0x7F}, {0x00,0x41,0x7F,0x41,0x00}, {0x20,0x40,0x41,0x3F,0x01}, {0x7F,0x08,0x14,0x22,0x41}, /* HIJK */
    {0x7F,0x40,0x40,0x40,0x40}, {0x7F,0x02,0x04,0x02,0x7F}, {0x7F,0x04,0x08,0x10,0x7F}, {0x3E,0x41,0x41,0x41,0x3E}, /* LMNO */
    {0x7F,0x09,0x09,0x09,0x06}, {0x3E,0x41,0x51,0x21,0x5E}, {0x7F,0x09,0x19,0x29,0x46}, {0x46,0x49,0x49,0x49,0x31}, /* PQRS */
    {0x01,0x01,0x7F,0x01,0x01}, {0x3F,0x40,0x40,0x40,0x3F}, {0x1F,0x20,0x40,0x20,0x1F}, {0x7F,0x20,0x18,0x20,0x7F}, /* TUVW */
    {0x63,0x14,0x08,0x14,0x63}, {0x03,0x04,0x78,0x04,0x03}, {0x61,0x51,0x49,0x45,0x43}, {0x00,0x00,0x7F,0x41,0x41}, /* XYZ[ */
    {0x02,0x04,0x08,0x10,0x20}, {0x41,0x41,0x7F,0x00,0x00}, {0x04,0x02,0x01,0x02,0x04}, {0x40,0x40,0x40,0x40,0x40}, /* \]^_ */
    {0x00,0x01,0x02,0x04,0x00}, {0x20,0x54,0x54,0x54,0x78}, {0x7F,0x48,0x44,0x44,0x38}, {0x38,0x44,0x44,0x44,0x20}, /* `abc */
    {0x38,0x44,0x44,0x48,0x7F}, {0x38,0x54,0x54,0x54,0x18}, {0x08,0x7E,0x09,0x01,0x02}, {0x08,0x14,0x54,0x54,0x3C}, /* defg */
    {0x7F,0x08,0x04,0x04,0x78}, {0x00,0x44,0x7D,0x40,0x00}, {0x20,0x40,0x44,0x3D,0x00}, {0x00,0x7F,0x10,0x28,0x44}, /* hijk */
    {0x00,0x41,0x7F,0x40,0x00}, {0x7C,0x04,0x18,0x04,0x78}, {0x7C,0x08,0x04,0x04,0x78}, {0x38,0x44,0x44,0x44,0x38}, /* lmno */
    {0x7C,0x14,0x14,0x14,0x08}, {0x08,0x14,0x14,0x18,0x7C}, {0x7C,0x08,0x04,0x04,0x08}, {0x48,0x54,0x54,0x54,0x20}, /* pqrs */
    {0x04,0x3F,0x44,0x40,0x20}, {0x3C,0x40,0x40,0x20,0x7C}, {0x1C,0x20,0x40,0x20,0x1C}, {0x3C,0x40,0x30,0x40,0x3C}, /* tuvw */
    {0x44,0x28,0x10,0x28,0x44}, {0x0C,0x50,0x50,0x50,0x3C}, {0x44,0x64,0x54,0x4C,0x44}, {0x00,0x08,0x36,0x41,0x00}, /* xyz{ */
    {0x00,0x00,0x7F,0x00,0x00}, {0x00,0x41,0x36,0x08,0x00}, {0x08,0x08,0x2A,0x1C,0x08},                             /* |}~  */
};

/* Note: oled_send_cmds aur oled_flush mutex khud nahi lete, caller leta hai */
static esp_err_t oled_send_cmds(const uint8_t *cmds, size_t len)
{
    uint8_t buf[32];
    if (len > sizeof(buf) - 1) {
        return ESP_ERR_INVALID_SIZE;
    }
    buf[0] = 0x00;                       /* control byte: aage commands hain */
    memcpy(&buf[1], cmds, len);
    return i2c_master_transmit(oled_dev, buf, len + 1, I2C_TIMEOUT_MS);
}

static bool oled_init(void)
{
    static const uint8_t init_cmds[] = {
        0xAE,             /* display off */
        0xD5, 0x80,       /* clock divide */
        0xA8, 0x3F,       /* multiplex 64 */
        0xD3, 0x00,       /* display offset 0 */
        0x40,             /* start line 0 */
        0x8D, 0x14,       /* charge pump on */
        0x20, 0x00,       /* horizontal addressing mode */
        0xA1,             /* segment remap */
        0xC8,             /* COM scan direction */
        0xDA, 0x12,       /* COM pins */
        0x81, 0xCF,       /* contrast */
        0xD9, 0xF1,       /* pre-charge */
        0xDB, 0x40,       /* VCOMH */
        0xA4,             /* RAM content dikhao */
        0xA6,             /* normal (not inverted) */
        0xAF,             /* display on */
    };
    return oled_send_cmds(init_cmds, sizeof(init_cmds)) == ESP_OK;
}

/* Poora frame bhejna DO alag I2C transactions hain:
 *   1) address window set karo (commands)
 *   2) 1024 bytes pixel data bhejo
 * Inke darmiyan koi aur task bus use na kare, is liye caller mutex leta hai. */
static bool oled_flush(void)
{
    static const uint8_t window[] = {
        0x21, 0x00, OLED_W - 1,     /* column 0..127 */
        0x22, 0x00, OLED_H / 8 - 1, /* page 0..7     */
    };
    if (oled_send_cmds(window, sizeof(window)) != ESP_OK) {
        return false;
    }

    static uint8_t tx[1 + sizeof(oled_buf)];
    tx[0] = 0x40;                        /* control byte: aage pixel data hai */
    memcpy(&tx[1], oled_buf, sizeof(oled_buf));
    return i2c_master_transmit(oled_dev, tx, sizeof(tx), I2C_TIMEOUT_MS) == ESP_OK;
}

static void oled_clear(void)
{
    memset(oled_buf, 0, sizeof(oled_buf));
}

/* line = 0..7 (har line 8 pixel oonchi), max 21 characters */
static void oled_print(int line, const char *text)
{
    int x = 0;
    for (const char *p = text; *p && x + 5 < OLED_W; p++) {
        char c = *p;
        if (c < 0x20 || c > 0x7E) {
            c = '?';
        }
        memcpy(&oled_buf[line * OLED_W + x], font5x7[c - 0x20], 5);
        x += 6;                          /* 5 pixel character + 1 pixel gap */
    }
}

/* ================================================================== */
/* ADC1: LDR aur gas sensor (potentiometer)                            */
/* ================================================================== */
static void adc_init(void)
{
    adc_oneshot_unit_init_cfg_t unit_cfg = {
        .unit_id = ADC_UNIT_1,
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&unit_cfg, &adc1));

    adc_oneshot_chan_cfg_t chan_cfg = {
        .atten = ADC_ATTEN_DB_12,          /* ~0 se 3.3V tak parh sake */
        .bitwidth = ADC_BITWIDTH_DEFAULT,  /* ESP32 par 12 bit: 0..4095 */
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc1, LDR_ADC_CHANNEL, &chan_cfg));
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc1, GAS_ADC_CHANNEL, &chan_cfg));
}

/* LDR module: roshni zyada = resistance kam = voltage kam.
 * Formula Wokwi photoresistor module ke datasheet values par hai
 * (2k fixed resistor, RL10 = 50k, gamma = 0.7). Real hardware par
 * apne LDR ke hisaab se calibrate karna hoga. */
static bool ldr_read_lux(float *lux)
{
    int raw = 0;
    if (adc_oneshot_read(adc1, LDR_ADC_CHANNEL, &raw) != ESP_OK) {
        return false;
    }
    const float vcc = 3.3f, gamma = 0.7f, rl10 = 50.0f;
    float v = raw * vcc / 4095.0f;
    if (v >= vcc - 0.01f) {
        *lux = 0.0f;                     /* bilkul andhera */
        return true;
    }
    if (v < 0.01f) {
        v = 0.01f;                       /* divide by zero se bacho */
    }
    float r = 2000.0f * v / (1.0f - v / vcc);
    *lux = powf(rl10 * 1e3f * powf(10.0f, gamma) / r, 1.0f / gamma);
    return true;
}

/* Potentiometer MQ-135 ki jagah: 0..4095 ko 0..1000 "ppm" mein badlo */
static bool gas_read_ppm(float *ppm)
{
    int raw = 0;
    if (adc_oneshot_read(adc1, GAS_ADC_CHANNEL, &raw) != ESP_OK) {
        return false;
    }
    *ppm = raw * 1000.0f / 4095.0f;
    return true;
}

/* ================================================================== */
/* Tasks                                                               */
/* ================================================================== */
static void sensor_task(void *arg)
{
    TickType_t last_wake = xTaskGetTickCount();

    while (1) {
        sensor_data_t d = {0};

        /* DHT22: I2C par nahi hai, is liye mutex ki zaroorat nahi */
        d.dht_ok = dht_read(&d.temperature, &d.humidity);

        /* MPU6050: shared I2C bus, pehle mutex lo */
        if (xSemaphoreTake(i2c_mutex, pdMS_TO_TICKS(200)) == pdTRUE) {
            d.mpu_ok = mpu_read_accel(&d.ax, &d.ay, &d.az);
            xSemaphoreGive(i2c_mutex);
        } else {
            ESP_LOGW(TAG, "sensor_task: I2C mutex nahi mila");
        }

        /* Analog sensors (sirf yahi task ADC use karta hai, mutex nahi chahiye) */
        d.adc_ok = ldr_read_lux(&d.lux) && gas_read_ppm(&d.gas_ppm);

        /* Alert check: event group bit se alert_task ko batao */
        d.alert = (d.adc_ok && d.gas_ppm > GAS_ALERT_PPM) ||
                  (d.dht_ok && d.temperature > TEMP_ALERT_C);
        if (d.alert) {
            xEventGroupSetBits(net_events, ALERT_BIT);
        } else {
            xEventGroupClearBits(net_events, ALERT_BIT);
        }

        /* Ek hi reading do consumers ko: display aur MQTT */
        if (xQueueSend(display_queue, &d, pdMS_TO_TICKS(100)) != pdTRUE) {
            ESP_LOGW(TAG, "display_queue full, reading drop");
        }
        if (xQueueSend(mqtt_queue, &d, 0) != pdTRUE) {
            ESP_LOGW(TAG, "mqtt_queue full, reading drop");
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(SENSOR_PERIOD_MS));
    }
}

static void display_task(void *arg)
{
    sensor_data_t d;
    char line[24];

    while (1) {
        /* Jab tak naya data na aaye, yeh task so raha hai (CPU free) */
        if (xQueueReceive(display_queue, &d, portMAX_DELAY) != pdTRUE) {
            continue;
        }

        /* Serial monitor */
        if (d.dht_ok) {
            printf("DHT22  : %.1f C, %.1f %%\n", d.temperature, d.humidity);
        } else {
            printf("DHT22  : read error\n");
        }
        if (d.mpu_ok) {
            printf("MPU6050: ax=%.2f ay=%.2f az=%.2f g\n", d.ax, d.ay, d.az);
        } else {
            printf("MPU6050: read error\n");
        }
        if (d.adc_ok) {
            printf("Light  : %.0f lux, Gas: %.0f ppm%s\n", d.lux, d.gas_ppm,
                   d.alert ? "   <<< ALERT >>>" : "");
        } else {
            printf("ADC    : read error\n");
        }

        /* OLED buffer RAM mein banao (yahan I2C use nahi ho raha) */
        oled_clear();
        oled_print(0, d.alert ? "Sensor Station !ALERT" : "Sensor Station");
        oled_print(1, "--------------------");
        if (d.dht_ok) {
            snprintf(line, sizeof(line), "T:%.1fC  H:%.1f%%", d.temperature, d.humidity);
        } else {
            snprintf(line, sizeof(line), "DHT22 error");
        }
        oled_print(2, line);
        if (d.adc_ok) {
            snprintf(line, sizeof(line), "Light: %.0f lux", d.lux);
            oled_print(3, line);
            snprintf(line, sizeof(line), "Gas  : %.0f ppm", d.gas_ppm);
            oled_print(5, line);
        } else {
            oled_print(3, "ADC error");
        }
        if (d.mpu_ok) {
            snprintf(line, sizeof(line), "AX:%.2f AY:%.2f", d.ax, d.ay);
            oled_print(6, line);
            snprintf(line, sizeof(line), "AZ:%.2f g", d.az);
            oled_print(7, line);
        } else {
            oled_print(6, "MPU6050 error");
        }

        /* Network status event group se parho (wait nahi, sirf check) */
        EventBits_t bits = xEventGroupGetBits(net_events);
        snprintf(line, sizeof(line), "WiFi:%s MQTT:%s",
                 (bits & WIFI_CONNECTED_BIT) ? "OK" : "--",
                 (bits & MQTT_CONNECTED_BIT) ? "OK" : "--");
        oled_print(4, line);

        /* Ab bus par bhejna hai: mutex lo, frame bhejo, mutex wapis do */
        if (xSemaphoreTake(i2c_mutex, pdMS_TO_TICKS(200)) == pdTRUE) {
            if (!oled_flush()) {
                ESP_LOGW(TAG, "OLED write fail");
            }
            xSemaphoreGive(i2c_mutex);
        } else {
            ESP_LOGW(TAG, "display_task: I2C mutex nahi mila");
        }
    }
}

/* ================================================================== */
/* Alert LED                                                           */
/* ================================================================== */
static void alert_task(void *arg)
{
    gpio_reset_pin(LED_GPIO);
    gpio_set_direction(LED_GPIO, GPIO_MODE_OUTPUT);
    gpio_set_level(LED_GPIO, 0);

    while (1) {
        /* ALERT_BIT ka intezar: tab tak task so raha hai */
        xEventGroupWaitBits(net_events, ALERT_BIT, pdFALSE, pdTRUE, portMAX_DELAY);
        ESP_LOGW(TAG, "ALERT! LED blink shuru");

        /* Jab tak bit set hai, blink karo */
        while (xEventGroupGetBits(net_events) & ALERT_BIT) {
            gpio_set_level(LED_GPIO, 1);
            vTaskDelay(pdMS_TO_TICKS(250));
            gpio_set_level(LED_GPIO, 0);
            vTaskDelay(pdMS_TO_TICKS(250));
        }
        ESP_LOGI(TAG, "Alert khatam, LED off");
    }
}

/* ================================================================== */
/* Wi-Fi                                                               */
/* ================================================================== */
static void wifi_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        /* Bit clear: baqi tasks ko pata chal jaye ke network gaya */
        xEventGroupClearBits(net_events, WIFI_CONNECTED_BIT);
        ESP_LOGW(TAG, "Wi-Fi disconnected");
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *e = (ip_event_got_ip_t *)data;
        ESP_LOGI(TAG, "Wi-Fi connected, IP: " IPSTR, IP2STR(&e->ip_info.ip));
        xEventGroupSetBits(net_events, WIFI_CONNECTED_BIT);
    }
}

static void wifi_task(void *arg)
{
    ESP_ERROR_CHECK(esp_netif_init());
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t init_cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&init_cfg));

    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, wifi_event_handler, NULL));

    wifi_config_t wifi_cfg = {
        .sta = {
            .ssid = WIFI_SSID,
            .password = WIFI_PASS,
            .channel = WIFI_CHANNEL,
            .threshold.authmode = WIFI_AUTH_OPEN,
        },
    };
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_cfg));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_LOGI(TAG, "Wi-Fi start, '%s' se connect ho raha hai...", WIFI_SSID);

    /* Watchdog loop: agar connection gaya to har 5 sec reconnect try */
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(5000));
        if ((xEventGroupGetBits(net_events) & WIFI_CONNECTED_BIT) == 0) {
            ESP_LOGI(TAG, "Wi-Fi reconnect try...");
            esp_wifi_connect();
        }
    }
}

/* ================================================================== */
/* MQTT                                                                */
/* ================================================================== */
static void mqtt_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    switch ((esp_mqtt_event_id_t)id) {
    case MQTT_EVENT_CONNECTED:
        ESP_LOGI(TAG, "MQTT connected");
        xEventGroupSetBits(net_events, MQTT_CONNECTED_BIT);
        esp_mqtt_client_publish(mqtt_client, MQTT_STATUS, "online", 0, 1, 1);
        break;
    case MQTT_EVENT_DISCONNECTED:
        ESP_LOGW(TAG, "MQTT disconnected");
        xEventGroupClearBits(net_events, MQTT_CONNECTED_BIT);
        break;
    case MQTT_EVENT_ERROR:
        ESP_LOGW(TAG, "MQTT error");
        break;
    default:
        break;
    }
}

static void mqtt_task(void *arg)
{
    /* Jab tak Wi-Fi na mile, yeh task yahin so raha hai (CPU use nahi) */
    ESP_LOGI(TAG, "mqtt_task: Wi-Fi ka intezar...");
    xEventGroupWaitBits(net_events, WIFI_CONNECTED_BIT, pdFALSE, pdTRUE, portMAX_DELAY);

    esp_mqtt_client_config_t cfg = {
        .broker.address.uri = MQTT_BROKER_URI,
        .session.last_will = {
            .topic = MQTT_STATUS,
            .msg = "offline",
            .qos = 1,
            .retain = 1,
        },
    };
    mqtt_client = esp_mqtt_client_init(&cfg);
    esp_mqtt_client_register_event(mqtt_client, ESP_EVENT_ANY_ID, mqtt_event_handler, NULL);
    esp_mqtt_client_start(mqtt_client);   /* reconnect client khud karta hai */

    sensor_data_t d;
    char json[256];
    while (1) {
        if (xQueueReceive(mqtt_queue, &d, portMAX_DELAY) != pdTRUE) {
            continue;
        }
        if ((xEventGroupGetBits(net_events) & MQTT_CONNECTED_BIT) == 0) {
            ESP_LOGW(TAG, "MQTT offline, reading skip");
            continue;
        }

        int n = snprintf(json, sizeof(json),
                         "{\"temp\":%.1f,\"hum\":%.1f,\"ax\":%.2f,\"ay\":%.2f,\"az\":%.2f,"
                         "\"lux\":%.0f,\"gas_ppm\":%.0f,\"alert\":%s,"
                         "\"dht_ok\":%s,\"mpu_ok\":%s,\"adc_ok\":%s}",
                         d.temperature, d.humidity, d.ax, d.ay, d.az,
                         d.lux, d.gas_ppm, d.alert ? "true" : "false",
                         d.dht_ok ? "true" : "false", d.mpu_ok ? "true" : "false",
                         d.adc_ok ? "true" : "false");

        int msg_id = esp_mqtt_client_publish(mqtt_client, MQTT_TOPIC, json, n, 0, 0);
        if (msg_id < 0) {
            ESP_LOGW(TAG, "MQTT publish fail");
        } else {
            ESP_LOGI(TAG, "MQTT -> %s", json);
        }
    }
}

/* ================================================================== */
void app_main(void)
{
    ESP_LOGI(TAG, "Stage 4: sensors + LDR + gas + LED alert + Wi-Fi + MQTT");

    /* Wi-Fi ko NVS (flash storage) chahiye */
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    display_queue = xQueueCreate(5, sizeof(sensor_data_t));
    mqtt_queue    = xQueueCreate(5, sizeof(sensor_data_t));
    i2c_mutex     = xSemaphoreCreateMutex();
    net_events    = xEventGroupCreate();
    if (!display_queue || !mqtt_queue || !i2c_mutex || !net_events) {
        ESP_LOGE(TAG, "Queue / mutex / event group nahi bana (memory?)");
        return;
    }

    dht_init();
    adc_init();
    i2c_bus_init();

    /* Init ke waqt abhi tasks nahi chal rahe, phir bhi aadat ke liye mutex lo */
    xSemaphoreTake(i2c_mutex, portMAX_DELAY);
    if (!mpu_init()) {
        ESP_LOGE(TAG, "MPU6050 nahi mila (address 0x68, SDA 21, SCL 22 check karein)");
    }
    if (!oled_init()) {
        ESP_LOGE(TAG, "OLED nahi mila (address 0x3C check karein)");
    }
    xSemaphoreGive(i2c_mutex);

    /* Display task ki priority sensor task se kam: readings pehle */
    xTaskCreate(sensor_task, "sensor_task", 4096, NULL, 5, NULL);
    xTaskCreate(display_task, "display_task", 4096, NULL, 4, NULL);
    xTaskCreate(alert_task,   "alert_task",   2048, NULL, 4, NULL);
    xTaskCreate(wifi_task,    "wifi_task",    4096, NULL, 3, NULL);
    xTaskCreate(mqtt_task,    "mqtt_task",    4096, NULL, 3, NULL);
}
