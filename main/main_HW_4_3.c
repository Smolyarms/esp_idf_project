#include <stdio.h>
#include <string.h>
#include <time.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_err.h"
#include "driver/gpio.h"

#include "driver/i2c_master.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_vendor.h"
#include "esp_lvgl_port.h"
#include "lvgl.h"
#include "onewire_bus.h"
#include "ds18b20.h"

static const char *TAG = "clock";

/* ---------- Конфігурація ---------- */
#define ONE_WIRE_BUS_GPIO         GPIO_NUM_4

#define I2C_PORT        I2C_NUM_0
#define PIN_SDA         GPIO_NUM_8
#define PIN_SCL         GPIO_NUM_9
#define I2C_FREQ_HZ     100000          /* DS1307 максимум 100 кГц */

#define OLED_ADDR       0x3C
#define OLED_W          128
#define OLED_H          64

#define DS1307_ADDR     0x68
#define DS1307_REG_SEC  0x00

/* ---------- Глобальні дескриптори ---------- */
static i2c_master_bus_handle_t s_bus;
static i2c_master_dev_handle_t s_rtc;
static lv_obj_t *s_lbl_time_hm;
static lv_obj_t *s_lbl_time_hm_bold_overlay;
static lv_obj_t *s_lbl_time_seconds;
static lv_obj_t *s_lbl_date;
static lv_obj_t *s_lbl_temp;
static float s_temperature = 0.0f;
static bool s_temperature_ok;
static onewire_bus_handle_t s_onewire_bus;
static ds18b20_device_handle_t s_ds18b20;

static void display_align_time(void);

/* ---------- BCD ---------- */
static inline uint8_t bcd2bin(uint8_t v) { return (v >> 4) * 10 + (v & 0x0F); }
static inline uint8_t bin2bcd(uint8_t v) { return ((v / 10) << 4) | (v % 10); }

/* ====================================================================
 *  I2C шина
 * ==================================================================== */
static void i2c_bus_init(void)
{
    i2c_master_bus_config_t cfg = {
        .i2c_port = I2C_PORT,
        .sda_io_num = PIN_SDA,
        .scl_io_num = PIN_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&cfg, &s_bus));
}

/* ====================================================================
 *  DS1307
 * ==================================================================== */
static esp_err_t rtc_write_time(const struct tm *t)
{
    uint8_t buf[8] = {
        DS1307_REG_SEC,
        bin2bcd(t->tm_sec) & 0x7F,              /* CH = 0 -> годинник іде */
        bin2bcd(t->tm_min),
        bin2bcd(t->tm_hour),                    /* 24-годинний режим */
        bin2bcd(t->tm_wday + 1),                /* 1..7 */
        bin2bcd(t->tm_mday),
        bin2bcd(t->tm_mon + 1),
        bin2bcd(t->tm_year - 100),              /* 2000..2099 */
    };
    return i2c_master_transmit(s_rtc, buf, sizeof(buf), 100);
}

/* Зчитування часу. Повертає ESP_ERR_INVALID_STATE, якщо годинник зупинений (CH=1) */
static esp_err_t rtc_read_time(struct tm *t)
{
    uint8_t reg = DS1307_REG_SEC;
    uint8_t d[7];

    esp_err_t err = i2c_master_transmit(s_rtc, &reg, 1, 200);
    if (err != ESP_OK) return err;

    err = i2c_master_receive(s_rtc, d, sizeof(d), 200);
    if (err != ESP_OK) return err;

    if (d[0] & 0x80) return ESP_ERR_INVALID_STATE;

    memset(t, 0, sizeof(*t));
    t->tm_sec  = bcd2bin(d[0] & 0x7F);
    t->tm_min  = bcd2bin(d[1] & 0x7F);
    t->tm_hour = bcd2bin(d[2] & 0x3F);
    t->tm_mday = bcd2bin(d[4] & 0x3F);
    t->tm_mon  = bcd2bin(d[5] & 0x1F) - 1;
    t->tm_year = bcd2bin(d[6]) + 100;

    /* День тижня обчислюємо самі (регістр DS1307 може бути невірним) */
    struct tm tmp = *t;
    tmp.tm_isdst = -1;
    mktime(&tmp);
    t->tm_wday = tmp.tm_wday;
    t->tm_yday = tmp.tm_yday;
    return ESP_OK;
}

/* Встановлення часу компіляції (використовується, якщо годинник зупинений) */
static void rtc_set_from_build_time(void)
{
    static const char *months = "JanFebMarAprMayJunJulAugSepOctNovDec";
    char mon[4] = {0};
    int d, y, hh, mm, ss;
    sscanf(__DATE__, "%3s %d %d", mon, &d, &y);
    sscanf(__TIME__, "%d:%d:%d", &hh, &mm, &ss);

    struct tm t = {
        .tm_sec = ss, .tm_min = mm, .tm_hour = hh,
        .tm_mday = d, .tm_mon = (strstr(months, mon) - months) / 3,
        .tm_year = y - 1900, .tm_isdst = -1,
    };
    mktime(&t);                                  /* заповнює tm_wday */
    ESP_ERROR_CHECK(rtc_write_time(&t));
    ESP_LOGW(TAG, "RTC був зупинений -> встановлено час збірки: %s %s", __DATE__, __TIME__);
}

static void rtc_init(void)
{
    i2c_device_config_t dev = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = DS1307_ADDR,
        .scl_speed_hz = I2C_FREQ_HZ,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(s_bus, &dev, &s_rtc));

    struct tm t;
    esp_err_t err = rtc_read_time(&t);
    if (err == ESP_ERR_INVALID_STATE) {
        rtc_set_from_build_time();
    } else if (err != ESP_OK) {
        ESP_LOGE(TAG, "DS1307 не відповідає: %s", esp_err_to_name(err));
    }
}

/* ====================================================================
 *  DS18B20 по шині 1-Wire
 * ==================================================================== */
static esp_err_t ds18b20_init(void)
{
    const onewire_bus_config_t bus_config = {
        .bus_gpio_num = ONE_WIRE_BUS_GPIO,
        .flags = { .en_pull_up = true },
    };
    const onewire_bus_rmt_config_t rmt_config = {
        .max_rx_bytes = 10,
    };
    esp_err_t err = onewire_new_bus_rmt(&bus_config, &rmt_config, &s_onewire_bus);
    if (err != ESP_OK) return err;

    err = onewire_bus_reset(s_onewire_bus);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "1-Wire bus has no responding device: %s", esp_err_to_name(err));
        esp_err_t cleanup_err = onewire_bus_del(s_onewire_bus);
        if (cleanup_err != ESP_OK) {
            ESP_LOGE(TAG, "Failed to release 1-Wire bus: %s", esp_err_to_name(cleanup_err));
        }
        s_onewire_bus = NULL;
        return err;
    }

    const ds18b20_config_t sensor_config;
    err = ds18b20_new_device_from_bus(s_onewire_bus, &sensor_config, &s_ds18b20);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize DS18B20: %s", esp_err_to_name(err));
        esp_err_t cleanup_err = onewire_bus_del(s_onewire_bus);
        if (cleanup_err != ESP_OK) {
            ESP_LOGE(TAG, "Failed to release 1-Wire bus: %s", esp_err_to_name(cleanup_err));
        }
        s_onewire_bus = NULL;
    }
    return err;
}

/* ====================================================================
 *  Дисплей SSD1306 (esp_lcd + LVGL)
 * ==================================================================== */
static void display_init(void)
{
    /* 1. Панель I2C IO */
    esp_lcd_panel_io_handle_t io = NULL;
    esp_lcd_panel_io_i2c_config_t io_cfg = {
        .dev_addr = OLED_ADDR,
        .scl_speed_hz = I2C_FREQ_HZ,
        .control_phase_bytes = 1,
        .dc_bit_offset = 6,
        .lcd_cmd_bits = 8,
        .lcd_param_bits = 8,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_i2c(s_bus, &io_cfg, &io));

    /* 2. Драйвер SSD1306 */
    esp_lcd_panel_handle_t panel = NULL;
    esp_lcd_panel_ssd1306_config_t ssd_cfg = { .height = OLED_H };
    esp_lcd_panel_dev_config_t panel_cfg = {
        .bits_per_pixel = 1,
        .reset_gpio_num = GPIO_NUM_NC,
        .vendor_config = &ssd_cfg,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_ssd1306(io, &panel_cfg, &panel));
    ESP_ERROR_CHECK(esp_lcd_panel_reset(panel));
    ESP_ERROR_CHECK(esp_lcd_panel_init(panel));
    ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(panel, true));

    /* 3. LVGL */
    const lvgl_port_cfg_t lvgl_cfg = ESP_LVGL_PORT_INIT_CONFIG();
    ESP_ERROR_CHECK(lvgl_port_init(&lvgl_cfg));

    const lvgl_port_display_cfg_t disp_cfg = {
        .io_handle = io,
        .panel_handle = panel,
        .buffer_size = OLED_W * OLED_H,
        .double_buffer = true,
        .hres = OLED_W,
        .vres = OLED_H,
        .monochrome = true,
        .rotation = { .swap_xy = false, .mirror_x = false, .mirror_y = false },
    };
    lv_disp_t *disp = lvgl_port_add_disp(&disp_cfg);
    ESP_ERROR_CHECK(disp ? ESP_OK : ESP_FAIL);

    /* 4. Інтерфейс: час, дата і температура */
    lvgl_port_lock(0);
    lv_obj_t *scr = lv_disp_get_scr_act(disp);
    lv_obj_set_style_bg_color(scr, lv_color_black(), 0);
    lv_obj_set_style_bg_opa(scr, LV_OPA_COVER, 0);

    s_lbl_time_hm = lv_label_create(scr);
    lv_obj_set_style_text_font(s_lbl_time_hm, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(s_lbl_time_hm, lv_color_white(), 0);
    lv_label_set_text(s_lbl_time_hm, "--:--");

    /* A one-pixel offset thickens HH:MM; seconds remain a separate label. */
    s_lbl_time_hm_bold_overlay = lv_label_create(scr);
    lv_obj_set_style_text_font(s_lbl_time_hm_bold_overlay, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(s_lbl_time_hm_bold_overlay, lv_color_white(), 0);
    lv_label_set_text(s_lbl_time_hm_bold_overlay, "--:--");

    s_lbl_time_seconds = lv_label_create(scr);
    lv_obj_set_style_text_font(s_lbl_time_seconds, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(s_lbl_time_seconds, lv_color_white(), 0);
    lv_label_set_text(s_lbl_time_seconds, ":--");
    display_align_time();

    s_lbl_temp = lv_label_create(scr);
    lv_obj_set_style_text_font(s_lbl_temp, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(s_lbl_temp, lv_color_white(), 0);
    lv_label_set_text(s_lbl_temp, "--.- \xC2\xB0" "C");
    lv_obj_align(s_lbl_temp, LV_ALIGN_TOP_MID, 0, 27);

    s_lbl_date = lv_label_create(scr);
    lv_obj_set_style_text_font(s_lbl_date, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(s_lbl_date, lv_color_white(), 0);
    lv_label_set_text(s_lbl_date, "--- --.--.----");
    lv_obj_align(s_lbl_date, LV_ALIGN_TOP_MID, 0, 48);
    lvgl_port_unlock();
}

static void display_update(const struct tm *t)
{
    char time_hm_str[8];
    char time_seconds_str[4];
    char date_str[24];
    strftime(time_hm_str, sizeof(time_hm_str), "%H:%M", t);
    strftime(time_seconds_str, sizeof(time_seconds_str), ":%S", t);
    strftime(date_str, sizeof(date_str), "%a %d.%m.%Y", t);    /* Sat 14.02.2026 */

    if (lvgl_port_lock(100)) {
        lv_label_set_text(s_lbl_time_hm, time_hm_str);
        lv_label_set_text(s_lbl_time_hm_bold_overlay, time_hm_str);
        lv_label_set_text(s_lbl_time_seconds, time_seconds_str);
        lv_label_set_text(s_lbl_date, date_str);
        display_align_time();
        lv_obj_align(s_lbl_date, LV_ALIGN_TOP_MID, 0, 48);
        lvgl_port_unlock();
    }
}

static void display_update_temperature(void)
{
    char temp_str[24];
    if (s_temperature_ok) {
        snprintf(temp_str, sizeof(temp_str), "%.1f \xC2\xB0" "C", s_temperature);
    } else {
        snprintf(temp_str, sizeof(temp_str), "--.- \xC2\xB0" "C");
    }

    if (lvgl_port_lock(100)) {
        lv_label_set_text(s_lbl_temp, temp_str);
        lv_obj_align(s_lbl_temp, LV_ALIGN_TOP_MID, 0, 27);
        lvgl_port_unlock();
    }
}

static void display_align_time(void)
{
    const lv_coord_t hm_width = lv_obj_get_width(s_lbl_time_hm);
    const lv_coord_t seconds_width = lv_obj_get_width(s_lbl_time_seconds);
    const lv_coord_t total_width = hm_width + 1 + seconds_width;
    const lv_coord_t x = (OLED_W - total_width) / 2;

    lv_obj_set_pos(s_lbl_time_hm, x, 0);
    lv_obj_set_pos(s_lbl_time_hm_bold_overlay, x + 1, 0);
    lv_obj_set_pos(s_lbl_time_seconds, x + hm_width + 1, 0);
}

static void i2c_scan(void)
{
    for (uint8_t a = 0x08; a < 0x78; a++) {
        if (i2c_master_probe(s_bus, a, 50) == ESP_OK) {
            ESP_LOGI(TAG, "Знайдено пристрій: 0x%02X", a);
        }
    }
}

static void ds18b20_task(void *arg)
{
    (void)arg;

    while (1) {
        float temperature;
        esp_err_t err = ds18b20_trigger_temperature_conversion(s_ds18b20);
        if (err == ESP_OK) {
            err = ds18b20_get_temperature(s_ds18b20, &temperature);
        }
        s_temperature_ok = err == ESP_OK;
        if (s_temperature_ok) {
            s_temperature = temperature;
            ESP_LOGI(TAG, "DS18B20: %.1f C", s_temperature);
        } else {
            ESP_LOGW(TAG, "DS18B20 недоступний: %s", esp_err_to_name(err));
        }
        display_update_temperature();
        vTaskDelay(pdMS_TO_TICKS(5000));
    }
}

/* ====================================================================
 *  main
 * ==================================================================== */
void app_main(void)
{
    i2c_bus_init();
    i2c_scan();
    rtc_init();
    display_init();

    esp_err_t sensor_err = ds18b20_init();
    if (sensor_err == ESP_OK) {
        xTaskCreate(ds18b20_task, "ds18b20_task", 4096, NULL, 5, NULL);
    } else {
        s_temperature_ok = false;
        display_update_temperature();
        ESP_LOGE(TAG, "DS18B20 не знайдено на GPIO %d",
                 ONE_WIRE_BUS_GPIO);
    }

    struct tm now, last = { .tm_sec = -1 };
    while (1) {
        esp_err_t err = rtc_read_time(&now);
        if (err == ESP_OK) {
            if (now.tm_sec != last.tm_sec) {     /* оновлюємо рівно при зміні секунди */
                display_update(&now);
                last = now;
            }
        } else {
            ESP_LOGE(TAG, "Помилка читання RTC: %s", esp_err_to_name(err));
        }
        vTaskDelay(pdMS_TO_TICKS(200));          /* опитування 5 разів/с -> ≥1 оновлення/с */
    }
}