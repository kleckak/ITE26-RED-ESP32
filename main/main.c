#include <stdbool.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include <sys/time.h>
#include <time.h>

#include "dht.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/ledc.h"
#include "ds18b20.h"
#include "esp_check.h"
#include "esp_err.h"
#include "esp_event.h"
#include "mqtt_client.h"
#include "esp_netif.h"
#include "esp_netif_sntp.h"
#include "esp_wifi.h"
#include "esp_eap_client.h"
#include "secrets.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "onewire_bus.h"

#define POWER_LED_GPIO      GPIO_NUM_48
#define RGB_RED_GPIO        GPIO_NUM_46
#define RGB_GREEN_GPIO      GPIO_NUM_0
#define RGB_BLUE_GPIO       GPIO_NUM_45

#define RED_LED_PWM_TIMER   LEDC_TIMER_0
#define RED_LED_PWM_CHANNEL LEDC_CHANNEL_0
#define RED_LED_PWM_MAX     1023

#define DS18B20_POWER_GPIO  GPIO_NUM_38  // Arduino D11
#define DS18B20_DATA_GPIO   GPIO_NUM_21  // Arduino D10
#define DS18B20_GND_GPIO    GPIO_NUM_18  // Arduino D9

#define I2C_SDA_GPIO        GPIO_NUM_11  // Arduino A4 / SDA
#define I2C_SCL_GPIO        GPIO_NUM_12  // Arduino A5 / SCL
#define BH1750_GND_GPIO     GPIO_NUM_13  // Arduino A6
#define BH1750_POWER_GPIO   GPIO_NUM_14  // Arduino A7
#define BH1750_ADDRESS      0x23
#define BH1750_MODE         0x10         // Prubezne mereni, vysoke rozliseni

#define OLED_ADDRESS        0x3C
#define OLED_WIDTH          128
#define OLED_HEIGHT         32
#define OLED_BUFFER_SIZE    (OLED_WIDTH * OLED_HEIGHT / 8)

#define DHT11_POWER_GPIO    GPIO_NUM_43  // Arduino D1 / TX
#define DHT11_DATA_GPIO     GPIO_NUM_44  // Arduino D0 / RX

#define MEASUREMENT_INTERVAL_MS 60000

#define MQTT_BROKER_URI "mqtt://147.228.124.47:1883"
#define MQTT_USERNAME   "student"
#define MQTT_PASSWORD   SECRET_MQTT_PASSWORD
#define MQTT_TOPIC      "ite26/red"
#define MQTT_TEAM_NAME  "red"

typedef struct {
    const char *ssid;
    const char *password;
} wifi_network_t;

static const wifi_network_t WIFI_NETWORKS[] = {
    {SECRET_WIFI_1_SSID, SECRET_WIFI_1_PASSWORD},
    {SECRET_WIFI_2_SSID, SECRET_WIFI_2_PASSWORD},
};

#define WIFI_NETWORK_COUNT \
    (sizeof(WIFI_NETWORKS) / sizeof(WIFI_NETWORKS[0]))

static const char *TAG = "HW_ESP32";
static ds18b20_device_handle_t temperature_sensor;
static i2c_master_bus_handle_t i2c_bus;
static i2c_master_dev_handle_t light_sensor;
static i2c_master_dev_handle_t oled_display;
static bool temperature_sensor_ready;
static bool light_sensor_ready;
static size_t wifi_network_index;
static volatile bool wifi_connected;
static volatile float latest_temperature_c;
static volatile float latest_humidity_percent;
static volatile float latest_illuminance_lx;
static volatile bool latest_temperature_valid;
static volatile bool latest_humidity_valid;
static volatile bool latest_illuminance_valid;
static esp_mqtt_client_handle_t mqtt_client;
static bool mqtt_started;
static volatile bool mqtt_connected;

static void leds_init(void)
{
    const gpio_config_t config = {
        .pin_bit_mask = (1ULL << POWER_LED_GPIO) |
                        (1ULL << RGB_GREEN_GPIO) |
                        (1ULL << RGB_BLUE_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };

    ESP_ERROR_CHECK(gpio_config(&config));

    gpio_set_level(POWER_LED_GPIO, 0);

    // RGB LED je aktivni v nule: 1 = zhasnuto, 0 = rozsviceno.
    gpio_set_level(RGB_GREEN_GPIO, 1);
    gpio_set_level(RGB_BLUE_GPIO, 1);
}

static void red_led_init(void)
{
    const ledc_timer_config_t timer = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = LEDC_TIMER_10_BIT,
        .timer_num = RED_LED_PWM_TIMER,
        .freq_hz = 5000,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&timer));

    const ledc_channel_config_t channel = {
        .gpio_num = RGB_RED_GPIO,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = RED_LED_PWM_CHANNEL,
        .intr_type = LEDC_INTR_DISABLE,
        .timer_sel = RED_LED_PWM_TIMER,
        .duty = RED_LED_PWM_MAX,
        .hpoint = 0,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&channel));
}

static void red_led_set_brightness(int brightness)
{
    // RGB LED je aktivni v nule, proto se PWM strida obracene.
    uint32_t duty = RED_LED_PWM_MAX - brightness;
    ledc_set_duty(LEDC_LOW_SPEED_MODE, RED_LED_PWM_CHANNEL, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, RED_LED_PWM_CHANNEL);
}

static void red_led_task(void *argument)
{
    (void)argument;

    while (true) {
        if (!wifi_connected) {
            red_led_set_brightness(0);
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }

        for (int brightness = 0;
             brightness <= RED_LED_PWM_MAX && wifi_connected;
             brightness += 16) {
            red_led_set_brightness(brightness);
            vTaskDelay(pdMS_TO_TICKS(20));
        }

        for (int brightness = RED_LED_PWM_MAX;
             brightness >= 0 && wifi_connected;
             brightness -= 16) {
            red_led_set_brightness(brightness);
            vTaskDelay(pdMS_TO_TICKS(20));
        }
    }
}

static void power_led_task(void *argument)
{
    (void)argument;

    while (true) {
        if (wifi_connected) {
            gpio_set_level(POWER_LED_GPIO, 0);
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        gpio_set_level(POWER_LED_GPIO, 1);
        vTaskDelay(pdMS_TO_TICKS(500));

        gpio_set_level(POWER_LED_GPIO, 0);
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

static void temperature_sensor_power(bool enabled)
{
    if (enabled) {
        gpio_set_level(DS18B20_POWER_GPIO, 1);
        gpio_pullup_en(DS18B20_DATA_GPIO);
        vTaskDelay(pdMS_TO_TICKS(20));
    } else {
        // Vypne se i pull-up, aby se senzor nenapajel pres datovy pin.
        gpio_pullup_dis(DS18B20_DATA_GPIO);
        gpio_set_level(DS18B20_POWER_GPIO, 0);
    }
}

static esp_err_t temperature_sensor_init(void)
{
    // D9 funguje jako GND, D11 napaji senzor pouze behem mereni.
    ESP_ERROR_CHECK(gpio_reset_pin(DS18B20_GND_GPIO));
    ESP_ERROR_CHECK(gpio_set_direction(DS18B20_GND_GPIO, GPIO_MODE_OUTPUT));
    ESP_ERROR_CHECK(gpio_set_level(DS18B20_GND_GPIO, 0));

    ESP_ERROR_CHECK(gpio_reset_pin(DS18B20_POWER_GPIO));
    ESP_ERROR_CHECK(gpio_set_direction(DS18B20_POWER_GPIO, GPIO_MODE_OUTPUT));
    temperature_sensor_power(true);

    const onewire_bus_config_t bus_config = {
        .bus_gpio_num = DS18B20_DATA_GPIO,
        .flags = {
            .en_pull_up = true,
        },
    };

    const onewire_bus_rmt_config_t rmt_config = {
        .max_rx_bytes = 10,
    };

    onewire_bus_handle_t bus;
    esp_err_t result = onewire_new_bus_rmt(&bus_config, &rmt_config, &bus);

    if (result == ESP_OK) {
        const ds18b20_config_t sensor_config = {};
        result = ds18b20_new_device_from_bus(
            bus, &sensor_config, &temperature_sensor);
    }

    temperature_sensor_power(false);
    return result;
}

static esp_err_t read_temperature(float *temperature_c)
{
    if (!temperature_sensor_ready) {
        return ESP_ERR_INVALID_STATE;
    }

    temperature_sensor_power(true);

    esp_err_t result =
        ds18b20_trigger_temperature_conversion(temperature_sensor);

    if (result == ESP_OK) {
        result = ds18b20_get_temperature(
            temperature_sensor, temperature_c);
    }

    temperature_sensor_power(false);
    return result;
}

static esp_err_t light_sensor_init(void)
{
    // BH1750: A6 funguje jako GND a A7 jako 3,3V napajeni.
    const gpio_config_t power_config = {
        .pin_bit_mask = (1ULL << BH1750_GND_GPIO) |
                        (1ULL << BH1750_POWER_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };

    ESP_ERROR_CHECK(gpio_config(&power_config));
    ESP_ERROR_CHECK(gpio_set_level(BH1750_GND_GPIO, 0));
    ESP_ERROR_CHECK(gpio_set_level(BH1750_POWER_GPIO, 1));
    vTaskDelay(pdMS_TO_TICKS(10));

    const i2c_master_bus_config_t bus_config = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = I2C_SDA_GPIO,
        .scl_io_num = I2C_SCL_GPIO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };

    esp_err_t result = i2c_new_master_bus(&bus_config, &i2c_bus);
    if (result != ESP_OK) {
        return result;
    }

    const i2c_device_config_t sensor_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = BH1750_ADDRESS,
        .scl_speed_hz = 100000,
    };

    result = i2c_master_bus_add_device(
        i2c_bus, &sensor_config, &light_sensor);
    if (result != ESP_OK) {
        return result;
    }

    const uint8_t mode = BH1750_MODE;
    return i2c_master_transmit(light_sensor, &mode, 1, 1000);
}

static esp_err_t oled_send_commands(const uint8_t *commands, size_t count)
{
    uint8_t data[32];

    if (count + 1 > sizeof(data)) {
        return ESP_ERR_INVALID_SIZE;
    }

    data[0] = 0x00;  // Nasleduji prikazy pro SSD1306.
    memcpy(&data[1], commands, count);
    return i2c_master_transmit(oled_display, data, count + 1, 1000);
}

static void oled_set_pixel(uint8_t *buffer, int x, int y)
{
    if (x >= 0 && x < OLED_WIDTH && y >= 0 && y < OLED_HEIGHT) {
        buffer[x + (y / 8) * OLED_WIDTH] |= 1U << (y % 8);
    }
}

static const uint8_t *oled_get_glyph(char character)
{
    static const uint8_t digits[10][5] = {
        {0x3E, 0x51, 0x49, 0x45, 0x3E},
        {0x00, 0x42, 0x7F, 0x40, 0x00},
        {0x42, 0x61, 0x51, 0x49, 0x46},
        {0x21, 0x41, 0x45, 0x4B, 0x31},
        {0x18, 0x14, 0x12, 0x7F, 0x10},
        {0x27, 0x45, 0x45, 0x45, 0x39},
        {0x3C, 0x4A, 0x49, 0x49, 0x30},
        {0x01, 0x71, 0x09, 0x05, 0x03},
        {0x36, 0x49, 0x49, 0x49, 0x36},
        {0x06, 0x49, 0x49, 0x29, 0x1E},
    };
    static const uint8_t letter_r[5] = {0x7F, 0x09, 0x19, 0x29, 0x46};
    static const uint8_t letter_e[5] = {0x7F, 0x49, 0x49, 0x49, 0x41};
    static const uint8_t letter_d[5] = {0x7F, 0x41, 0x41, 0x22, 0x1C};
    static const uint8_t letter_c[5] = {0x3E, 0x41, 0x41, 0x41, 0x22};
    static const uint8_t letter_l[5] = {0x00, 0x41, 0x7F, 0x40, 0x00};
    static const uint8_t letter_x[5] = {0x44, 0x28, 0x10, 0x28, 0x44};
    static const uint8_t percent[5] = {0x23, 0x13, 0x08, 0x64, 0x62};
    static const uint8_t minus[5] = {0x08, 0x08, 0x08, 0x08, 0x08};
    static const uint8_t dot[5] = {0x00, 0x60, 0x60, 0x00, 0x00};
    static const uint8_t space[5] = {0};

    if (character >= '0' && character <= '9') {
        return digits[character - '0'];
    }

    switch (character) {
    case 'R': return letter_r;
    case 'E': return letter_e;
    case 'D': return letter_d;
    case 'C': return letter_c;
    case 'l': return letter_l;
    case 'x': return letter_x;
    case '%': return percent;
    case '-': return minus;
    case '.': return dot;
    default: return space;
    }
}

static void oled_draw_letter(uint8_t *buffer,
                             int x,
                             int y,
                             const uint8_t letter[5],
                             int scale)
{
    for (int column = 0; column < 5; column++) {
        for (int row = 0; row < 7; row++) {
            if ((letter[column] & (1U << row)) == 0) {
                continue;
            }

            for (int dx = 0; dx < scale; dx++) {
                for (int dy = 0; dy < scale; dy++) {
                    oled_set_pixel(buffer,
                                   x + column * scale + dx,
                                   y + row * scale + dy);
                }
            }
        }
    }
}

static esp_err_t oled_present(const uint8_t *buffer, bool inverted)
{
    const uint8_t display_mode = inverted ? 0xA7 : 0xA6;
    ESP_RETURN_ON_ERROR(
        oled_send_commands(&display_mode, 1),
        TAG, "Nelze nastavit inverzi OLED");

    const uint8_t area_commands[] = {
        0x21, 0x00, OLED_WIDTH - 1,
        0x22, 0x00, OLED_HEIGHT / 8 - 1,
    };
    ESP_RETURN_ON_ERROR(
        oled_send_commands(area_commands, sizeof(area_commands)),
        TAG, "Nelze nastavit oblast OLED");

    uint8_t data[OLED_BUFFER_SIZE + 1];
    data[0] = 0x40;
    memcpy(&data[1], buffer, OLED_BUFFER_SIZE);
    return i2c_master_transmit(oled_display, data, sizeof(data), 1000);
}

static esp_err_t oled_show_text(const char *text, bool inverted)
{
    uint8_t buffer[OLED_BUFFER_SIZE] = {0};
    const int scale = 3;
    const int length = strlen(text);
    const int text_width = length * 6 * scale - scale;
    const int x = (OLED_WIDTH - text_width) / 2;
    const int y = (OLED_HEIGHT - 7 * scale) / 2;

    for (int index = 0; index < length; index++) {
        oled_draw_letter(buffer,
                         x + index * 6 * scale,
                         y,
                         oled_get_glyph(text[index]),
                         scale);
    }

    return oled_present(buffer, inverted);
}

static esp_err_t oled_show_red(void)
{
    return oled_show_text("RED", false);
}

static esp_err_t oled_show_value(float value, bool valid, const char *unit)
{
    char text[12];
    if (valid) {
        snprintf(text, sizeof(text), "%.1f%s", (double)value, unit);
    } else {
        snprintf(text, sizeof(text), "--%s", unit);
    }

    return oled_show_text(text, false);
}

static void oled_task(void *argument)
{
    (void)argument;

    // Tento cyklus bezi vzdy, nezavisle na stavu Wi-Fi.
    while (true) {
        oled_show_red();
        vTaskDelay(pdMS_TO_TICKS(5000));

        oled_show_value(latest_temperature_c,
                        latest_temperature_valid, "C");
        vTaskDelay(pdMS_TO_TICKS(5000));

        oled_show_value(latest_humidity_percent,
                        latest_humidity_valid, "%");
        vTaskDelay(pdMS_TO_TICKS(5000));

        oled_show_value(latest_illuminance_lx,
                        latest_illuminance_valid, "lx");
        vTaskDelay(pdMS_TO_TICKS(5000));
    }
}

static esp_err_t oled_init(void)
{
    if (i2c_bus == NULL) {
        return ESP_ERR_INVALID_STATE;
    }

    const i2c_device_config_t display_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = OLED_ADDRESS,
        .scl_speed_hz = 100000,
    };

    ESP_RETURN_ON_ERROR(
        i2c_master_bus_add_device(
            i2c_bus, &display_config, &oled_display),
        TAG, "Nelze pridat OLED na I2C");

    // Inicializace SSD1306 pro displej 128 x 32 pixelu.
    const uint8_t init_commands[] = {
        0xAE,             // Displej vypnout behem nastaveni.
        0xD5, 0x80,       // Frekvence hodin.
        0xA8, 0x1F,       // Multiplex 1/32.
        0xD3, 0x00,       // Posun obrazu.
        0x40,             // Zacatek obrazu na radku 0.
        0x8D, 0x14,       // Zapnout vnitrni charge pump.
        0x20, 0x00,       // Horizontalni adresovani pameti.
        0xA1,             // Horizontalni zrcadleni.
        0xC8,             // Vertikalni zrcadleni.
        0xDA, 0x02,       // Nastaveni COM pro 128 x 32.
        0x81, 0x7F,       // Kontrast.
        0xD9, 0xF1,       // Pre-charge period.
        0xDB, 0x40,       // VCOMH.
        0xA4,             // Zobrazovat obsah RAM.
        0xA7,             // Inverze: bile pozadi, cerna grafika.
        0xAF,             // Displej zapnout.
    };

    ESP_RETURN_ON_ERROR(
        oled_send_commands(init_commands, sizeof(init_commands)),
        TAG, "Inicializace OLED selhala");

    return oled_show_red();
}

static esp_err_t read_illuminance(float *illuminance_lx)
{
    if (!light_sensor_ready) {
        return ESP_ERR_INVALID_STATE;
    }

    uint8_t data[2];
    esp_err_t result = i2c_master_receive(light_sensor, data, 2, 1000);
    if (result != ESP_OK) {
        return result;
    }

    uint16_t raw_value = ((uint16_t)data[0] << 8) | data[1];
    *illuminance_lx = raw_value / 1.2f;
    return ESP_OK;
}

static esp_err_t read_humidity(float *humidity_percent)
{
    // DHT11 je mezi merenimi vypnuty, aby zbytecne netopil.
    ESP_ERROR_CHECK(gpio_set_level(DHT11_POWER_GPIO, 1));
    ESP_ERROR_CHECK(gpio_set_pull_mode(DHT11_DATA_GPIO, GPIO_PULLUP_ONLY));
    vTaskDelay(pdMS_TO_TICKS(1500));

    float unused_temperature;
    esp_err_t result = dht_read_float_data(
        DHT_TYPE_DHT11,
        DHT11_DATA_GPIO,
        humidity_percent,
        &unused_temperature);

    // Prvni komunikace po zapnuti DHT11 muze selhat. Senzor zustane
    // zapnuty, dostane dalsi cas na ustaleni a cteni se jednou zopakuje.
    if (result != ESP_OK) {
        vTaskDelay(pdMS_TO_TICKS(1500));
        result = dht_read_float_data(
            DHT_TYPE_DHT11,
            DHT11_DATA_GPIO,
            humidity_percent,
            &unused_temperature);
    }

    // Odpoji se i pull-up, aby se vypnuty senzor nenapajel pres DATA.
    ESP_ERROR_CHECK(gpio_set_pull_mode(DHT11_DATA_GPIO, GPIO_FLOATING));
    ESP_ERROR_CHECK(gpio_set_level(DHT11_POWER_GPIO, 0));
    return result;
}

static void dht11_init(void)
{
    // GPIO43 (D1/TX) napaji DHT11 napetim priblizne 3,3 V.
    // GPIO44 (D0/RX) prenasi data a pouziva interni pull-up.
    // Konzole i programovani pouzivaji USB, proto je lze pouzit jako GPIO.
    ESP_ERROR_CHECK(gpio_reset_pin(DHT11_POWER_GPIO));
    ESP_ERROR_CHECK(
        gpio_set_direction(DHT11_POWER_GPIO, GPIO_MODE_OUTPUT));
    ESP_ERROR_CHECK(gpio_set_level(DHT11_POWER_GPIO, 0));

    ESP_ERROR_CHECK(gpio_reset_pin(DHT11_DATA_GPIO));
    ESP_ERROR_CHECK(
        gpio_set_pull_mode(DHT11_DATA_GPIO, GPIO_FLOATING));
}

static bool format_time(char *text, size_t text_size)
{
    struct timeval now;
    struct tm utc_time;

    gettimeofday(&now, NULL);
    gmtime_r(&now.tv_sec, &utc_time);

    if (utc_time.tm_year >= (2024 - 1900)) {
        char date_and_time[24];
        strftime(date_and_time, sizeof(date_and_time),
                 "%Y-%m-%dT%H:%M:%S", &utc_time);
        snprintf(text, text_size, "%s.%06ld",
                 date_and_time, (long)now.tv_usec);
        return true;
    }

    strlcpy(text, "cas-nesynchronizovan", text_size);
    return false;
}

static bool append_to_payload(char *payload,
                              size_t payload_size,
                              size_t *length,
                              const char *format,
                              ...)
{
    if (*length >= payload_size) {
        return false;
    }

    va_list arguments;
    va_start(arguments, format);
    int written = vsnprintf(payload + *length,
                            payload_size - *length,
                            format,
                            arguments);
    va_end(arguments);

    if (written < 0 || (size_t)written >= payload_size - *length) {
        return false;
    }

    *length += (size_t)written;
    return true;
}

static bool build_mqtt_payload(char *payload,
                               size_t payload_size,
                               const char *timestamp,
                               esp_err_t temperature_result,
                               float temperature_c,
                               esp_err_t humidity_result,
                               float humidity_percent,
                               esp_err_t light_result,
                               float illuminance_lx)
{
    size_t length = 0;
    int measurement_count = 0;

    if (!append_to_payload(payload, payload_size, &length,
                           "{\"team_name\":\"%s\","
                           "\"timestamp\":\"%s\"",
                           MQTT_TEAM_NAME, timestamp)) {
        return false;
    }

    if (temperature_result == ESP_OK) {
        if (!append_to_payload(payload, payload_size, &length,
                               ",\"temperature\":%.2f",
                               (double)temperature_c)) {
            return false;
        }
        measurement_count++;
    }

    if (humidity_result == ESP_OK &&
        humidity_percent >= 0.0f && humidity_percent <= 100.0f) {
        if (!append_to_payload(payload, payload_size, &length,
                               ",\"humidity\":%.1f",
                               (double)humidity_percent)) {
            return false;
        }
        measurement_count++;
    }

    if (light_result == ESP_OK) {
        int illumination = (int)(illuminance_lx + 0.5f);
        if (!append_to_payload(payload, payload_size, &length,
                               ",\"illumination\":%d", illumination)) {
            return false;
        }
        measurement_count++;
    }

    if (!append_to_payload(payload, payload_size, &length, "}")) {
        return false;
    }

    return measurement_count > 0;
}

static void mqtt_event_handler(void *argument,
                               esp_event_base_t event_base,
                               int32_t event_id,
                               void *event_data)
{
    (void)argument;
    (void)event_base;
    (void)event_data;

    if (event_id == MQTT_EVENT_CONNECTED) {
        mqtt_connected = true;
    } else if (event_id == MQTT_EVENT_DISCONNECTED ||
               event_id == MQTT_EVENT_ERROR) {
        mqtt_connected = false;
    }
}

static void mqtt_init(void)
{
    const esp_mqtt_client_config_t config = {
        .broker.address.uri = MQTT_BROKER_URI,
        .credentials.username = MQTT_USERNAME,
        .credentials.authentication.password = MQTT_PASSWORD,
    };

    mqtt_client = esp_mqtt_client_init(&config);
    ESP_ERROR_CHECK(mqtt_client == NULL ? ESP_FAIL : ESP_OK);
    ESP_ERROR_CHECK(esp_mqtt_client_register_event(
        mqtt_client, ESP_EVENT_ANY_ID, mqtt_event_handler, NULL));
}

static void measurement_task(void *argument)
{
    (void)argument;

    // BH1750 potrebuje po zapnuti cas na prvni mereni.
    vTaskDelay(pdMS_TO_TICKS(180));
    TickType_t last_wake_time = xTaskGetTickCount();
    unsigned int sent_count = 0;
    unsigned int unsent_count = 0;

    while (true) {
        float temperature_c = 0.0f;
        float humidity_percent = 0.0f;
        float illuminance_lx = 0.0f;

        esp_err_t temperature_result = read_temperature(&temperature_c);
        esp_err_t humidity_result = read_humidity(&humidity_percent);
        esp_err_t light_result = read_illuminance(&illuminance_lx);

        latest_temperature_c = temperature_c;
        latest_humidity_percent = humidity_percent;
        latest_illuminance_lx = illuminance_lx;
        latest_temperature_valid = (temperature_result == ESP_OK);
        latest_humidity_valid = (humidity_result == ESP_OK);
        latest_illuminance_valid = (light_result == ESP_OK);

        char timestamp[32];
        char payload[256];
        bool payload_valid = format_time(timestamp, sizeof(timestamp)) &&
            build_mqtt_payload(payload, sizeof(payload), timestamp,
                               temperature_result, temperature_c,
                               humidity_result, humidity_percent,
                               light_result, illuminance_lx);

        bool sent = false;
        if (payload_valid && mqtt_connected) {
            sent = esp_mqtt_client_publish(
                mqtt_client, MQTT_TOPIC, payload, 0, 0, 0) >= 0;
        }
        if (sent) {
            sent_count++;
        } else {
            unsent_count++;
        }
        printf("MQTT: odeslano=%u, neodeslano=%u\n",
               sent_count, unsent_count);

        // Pevna perioda: doba mereni a odeslani se nepricita k 60 sekundam.
        xTaskDelayUntil(
            &last_wake_time,
            pdMS_TO_TICKS(MEASUREMENT_INTERVAL_MS));
    }
}

static void wifi_apply_current_network(void)
{
    wifi_config_t wifi_config = {0};
#if USE_EDUROAM
    strlcpy((char *)wifi_config.sta.ssid, "eduroam",
            sizeof(wifi_config.sta.ssid));
    wifi_config.sta.threshold.authmode = WIFI_AUTH_WPA2_ENTERPRISE;
#else
    const wifi_network_t *network = &WIFI_NETWORKS[wifi_network_index];
    strlcpy((char *)wifi_config.sta.ssid,
            network->ssid, sizeof(wifi_config.sta.ssid));
    strlcpy((char *)wifi_config.sta.password,
            network->password, sizeof(wifi_config.sta.password));
#endif
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
}

static void wifi_event_handler(void *argument,
                               esp_event_base_t event_base,
                               int32_t event_id,
                               void *event_data)
{
    (void)argument;
    (void)event_data;

    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        ESP_ERROR_CHECK(esp_wifi_connect());
    }

    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        wifi_connected = false;
        mqtt_connected = false;
        wifi_network_index =
            (wifi_network_index + 1) % WIFI_NETWORK_COUNT;
        wifi_apply_current_network();
        ESP_ERROR_CHECK(esp_wifi_connect());
    }

    if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        wifi_connected = true;

        // MQTT se spousti az ve chvili, kdy ma ESP platnou IP adresu.
        if (!mqtt_started) {
            ESP_ERROR_CHECK(esp_mqtt_client_start(mqtt_client));
            mqtt_started = true;
        } else if (!mqtt_connected) {
            esp_mqtt_client_reconnect(mqtt_client);
        }
    }
}

static void wifi_init(void)
{
    esp_err_t result = nvs_flash_init();
    if (result == ESP_ERR_NVS_NO_FREE_PAGES ||
        result == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        result = nvs_flash_init();
    }
    ESP_ERROR_CHECK(result);

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    const esp_sntp_config_t sntp_config =
        ESP_NETIF_SNTP_DEFAULT_CONFIG("pool.ntp.org");
    ESP_ERROR_CHECK(esp_netif_sntp_init(&sntp_config));

    const wifi_init_config_t init_config = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&init_config));
    // Site se pri cestovani stridaji casto, proto konfiguraci neukladame
    // pri kazdem pokusu do flash pameti.
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));

    ESP_ERROR_CHECK(esp_event_handler_register(
        WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(
        IP_EVENT, IP_EVENT_STA_GOT_IP, wifi_event_handler, NULL));

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    wifi_apply_current_network();
#if USE_EDUROAM
    extern const unsigned char ca_start[] asm("_binary_isrg_root_x1_pem_start");
    extern const unsigned char ca_end[] asm("_binary_isrg_root_x1_pem_end");
    ESP_ERROR_CHECK(esp_eap_client_set_identity(
        (const uint8_t *)"anonymous@zcu.cz", strlen("anonymous@zcu.cz")));
    ESP_ERROR_CHECK(esp_eap_client_set_username(
        (const uint8_t *)EDUROAM_USERNAME, strlen(EDUROAM_USERNAME)));
    ESP_ERROR_CHECK(esp_eap_client_set_password(
        (const uint8_t *)EDUROAM_PASSWORD, strlen(EDUROAM_PASSWORD)));
    ESP_ERROR_CHECK(esp_eap_client_set_ca_cert(ca_start, ca_end - ca_start));
    // ESP-IDF pouziva jednu presnou domenu, nikoli seznam oddeleny stredniky.
    ESP_ERROR_CHECK(esp_eap_client_set_domain_name("radius.zcu.cz"));
    ESP_ERROR_CHECK(esp_eap_client_set_disable_time_check(false));
    ESP_ERROR_CHECK(esp_eap_client_set_eap_methods(ESP_EAP_TYPE_PEAP));
    ESP_ERROR_CHECK(esp_wifi_sta_enterprise_enable());
#endif
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_MIN_MODEM)); //WIFI_PS_MIN_MODEM //WIFI_PS_NONE
}

void app_main(void)
{
    // Pred pripojenim neni dostupne NTP: zaklad casu pro kontrolu certifikatu.
    // Po pripojeni cas zpresni SNTP. Je to pouze dolni odhad casu z buildu.
    const struct timeval build_time = {.tv_sec = FIRMWARE_BUILD_EPOCH};
    settimeofday(&build_time, NULL);
    leds_init();
    red_led_init();
    xTaskCreate(power_led_task, "power_led", 2048, NULL, 3, NULL);
    xTaskCreate(red_led_task, "red_led", 2048, NULL, 3, NULL);

    esp_err_t result = temperature_sensor_init();
    temperature_sensor_ready = (result == ESP_OK);

    result = light_sensor_init();
    light_sensor_ready = (result == ESP_OK);

    result = oled_init();
    if (result == ESP_OK) {
        xTaskCreate(oled_task, "oled", 3072, NULL, 3, NULL);
    }

    dht11_init();

    mqtt_init();
    wifi_init();

    xTaskCreate(measurement_task, "measurement", 4096, NULL, 4, NULL);
}
