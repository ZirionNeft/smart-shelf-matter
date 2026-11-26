#include "fan_bmp280.h"

#include <math.h>
#include <stdbool.h>
#include <stdint.h>

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/mcpwm_prelude.h"
#include "esp_check.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define FAN_GPIO               13
#define BMP_SDA_GPIO           21
#define BMP_SCL_GPIO           19  // GPIO22 is already used by shelf 7.
#define BMP_I2C_PORT           I2C_NUM_0
#define BMP_I2C_FREQ_HZ        50000  // Diagnostic: lower speed for existing 10k pull-ups.
#define AHT_I2C_ADDR           0x38
#define AHT_STATUS_BUSY        0x80
#define AHT_STATUS_CALIBRATED  0x08
#define AHT_MEASUREMENT_MS     90

// The output PWM controls the 12 V fan's POWER through an LR7843 module.
// This is not the 4-pin fan PWM input specification.
#define FAN_PWM_HZ             20000
#define FAN_TIMER_RES_HZ       1000000
#define FAN_PERIOD_TICKS       (FAN_TIMER_RES_HZ / FAN_PWM_HZ)

#define FAN_ON_TEMP_C          33.0f
#define FAN_OFF_TEMP_C         30.0f
#define FAN_FULL_TEMP_C        45.0f
#define FAN_MIN_DUTY_PERCENT   55
#define FAN_START_KICK_MS      1200
#define SENSOR_POLL_MS         2000
#define SENSOR_RETRY_MS        5000
#define FAN_STEP_PERCENT       8
#define TEMP_FILTER_ALPHA      0.25f

static const char *TAG = "fan_bmp280";

static mcpwm_cmpr_handle_t s_pwm_comparator;
static mcpwm_gen_handle_t s_pwm_generator;

static i2c_master_bus_handle_t s_i2c_bus;
static i2c_master_dev_handle_t s_bmp_dev;
static i2c_master_dev_handle_t s_aht_dev;
static const uint8_t s_bmp_addresses[] = {0x76, 0x77};
static i2c_master_dev_handle_t s_bmp_candidates[sizeof(s_bmp_addresses)];
static uint16_t s_dig_t1;
static int16_t s_dig_t2;
static int16_t s_dig_t3;
static struct {
    uint16_t p1;
    int16_t p2, p3, p4, p5, p6, p7, p8, p9;
} s_pressure_calibration;
static bool s_started;
static portMUX_TYPE s_readings_lock = portMUX_INITIALIZER_UNLOCKED;
static control_box_readings_t s_readings = {NAN, NAN, NAN};

static esp_err_t fan_set_duty(int percent)
{
    if (percent < 0) percent = 0;
    if (percent > 100) percent = 100;

    // Force levels avoid edge-case glitches at exactly 0% and 100%.
    if (percent == 0) {
        return mcpwm_generator_set_force_level(s_pwm_generator, 0, true);
    }
    if (percent == 100) {
        return mcpwm_generator_set_force_level(s_pwm_generator, 1, true);
    }

    const uint32_t cmp = (uint32_t)((percent * FAN_PERIOD_TICKS + 50) / 100);
    esp_err_t err = mcpwm_comparator_set_compare_value(s_pwm_comparator, cmp);
    if (err != ESP_OK) return err;
    return mcpwm_generator_set_force_level(s_pwm_generator, -1, true);
}

static esp_err_t fan_pwm_init(void)
{
    esp_err_t ret;
    mcpwm_timer_handle_t timer = NULL;
    mcpwm_oper_handle_t pwm_operator = NULL;
    mcpwm_cmpr_handle_t comparator = NULL;
    mcpwm_gen_handle_t generator = NULL;
    bool timer_enabled = false;

    // MCPWM is independent from LEDC used by the 8 Matter light channels.
    const mcpwm_timer_config_t timer_cfg = {
        .group_id = 0,
        .clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT,
        .resolution_hz = FAN_TIMER_RES_HZ,
        .period_ticks = FAN_PERIOD_TICKS,
        .count_mode = MCPWM_TIMER_COUNT_MODE_UP,
    };
    ESP_GOTO_ON_ERROR(mcpwm_new_timer(&timer_cfg, &timer), fail, TAG, "PWM timer");

    const mcpwm_operator_config_t operator_cfg = {.group_id = 0};
    ESP_GOTO_ON_ERROR(mcpwm_new_operator(&operator_cfg, &pwm_operator), fail, TAG, "PWM operator");
    ESP_GOTO_ON_ERROR(mcpwm_operator_connect_timer(pwm_operator, timer), fail, TAG, "PWM connect");

    const mcpwm_comparator_config_t comparator_cfg = {
        .flags.update_cmp_on_tez = true,
    };
    ESP_GOTO_ON_ERROR(mcpwm_new_comparator(pwm_operator, &comparator_cfg, &comparator), fail, TAG, "PWM comparator");

    const mcpwm_generator_config_t generator_cfg = {.gen_gpio_num = FAN_GPIO};
    ESP_GOTO_ON_ERROR(mcpwm_new_generator(pwm_operator, &generator_cfg, &generator), fail, TAG, "PWM generator");

    ESP_GOTO_ON_ERROR(mcpwm_generator_set_action_on_timer_event(
        generator,
        MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, MCPWM_TIMER_EVENT_EMPTY, MCPWM_GEN_ACTION_HIGH)
    ), fail, TAG, "PWM timer action");
    ESP_GOTO_ON_ERROR(mcpwm_generator_set_action_on_compare_event(
        generator,
        MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, comparator, MCPWM_GEN_ACTION_LOW)
    ), fail, TAG, "PWM compare action");

    // Start in failsafe full-speed mode until sensor readings are valid.
    ESP_GOTO_ON_ERROR(mcpwm_generator_set_force_level(generator, 1, true), fail, TAG, "PWM failsafe");
    ESP_GOTO_ON_ERROR(mcpwm_timer_enable(timer), fail, TAG, "PWM timer enable");
    timer_enabled = true;
    ESP_GOTO_ON_ERROR(mcpwm_timer_start_stop(timer, MCPWM_TIMER_START_NO_STOP), fail, TAG, "PWM start");
    s_pwm_comparator = comparator;
    s_pwm_generator = generator;
    return ESP_OK;

fail:
    if (timer_enabled) ESP_ERROR_CHECK_WITHOUT_ABORT(mcpwm_timer_disable(timer));
    if (generator) ESP_ERROR_CHECK_WITHOUT_ABORT(mcpwm_del_generator(generator));
    if (comparator) ESP_ERROR_CHECK_WITHOUT_ABORT(mcpwm_del_comparator(comparator));
    if (pwm_operator) ESP_ERROR_CHECK_WITHOUT_ABORT(mcpwm_del_operator(pwm_operator));
    if (timer) ESP_ERROR_CHECK_WITHOUT_ABORT(mcpwm_del_timer(timer));
    return ret;
}

static esp_err_t fan_gpio_full_speed(void)
{
    ESP_RETURN_ON_ERROR(gpio_reset_pin(FAN_GPIO), TAG, "Fan GPIO reset");
    ESP_RETURN_ON_ERROR(gpio_set_level(FAN_GPIO, 1), TAG, "Fan GPIO high");
    ESP_RETURN_ON_ERROR(gpio_set_direction(FAN_GPIO, GPIO_MODE_OUTPUT), TAG, "Fan GPIO output");
    return ESP_OK;
}

static esp_err_t bmp_read(uint8_t reg, uint8_t *out, size_t len)
{
    return i2c_master_transmit_receive(s_bmp_dev, &reg, 1, out, len, 200);
}

static esp_err_t bmp_write(uint8_t reg, uint8_t value)
{
    const uint8_t packet[2] = {reg, value};
    return i2c_master_transmit(s_bmp_dev, packet, sizeof(packet), 200);
}

static uint16_t uint16_le(const uint8_t *bytes)
{
    return (uint16_t)((uint16_t)bytes[0] | ((uint16_t)bytes[1] << 8));
}

static esp_err_t bmp_recover_bus(esp_err_t read_err)
{
    const int sda_before = gpio_get_level(BMP_SDA_GPIO);
    const int scl_before = gpio_get_level(BMP_SCL_GPIO);
    ESP_RETURN_ON_ERROR(i2c_master_bus_reset(s_i2c_bus), TAG, "BMP280 I2C bus reset");
    const int sda = gpio_get_level(BMP_SDA_GPIO);
    const int scl = gpio_get_level(BMP_SCL_GPIO);
    ESP_LOGW(TAG, "I2C recovery after %s: SDA %d->%d, SCL %d->%d",
             esp_err_to_name(read_err), sda_before, sda, scl_before, scl);
    if (!sda || !scl) {
        ESP_LOGW(TAG, "I2C line held low after recovery");
        return ESP_ERR_TIMEOUT;
    }

    // IDF 5.5.4 reports INVALID_STATE for several failed register transactions.
    // Its address-only probe distinguishes NACK from timeout. Use it only for
    // diagnostics after recovery so its fixed 100 kHz never gates a 50 kHz read.
    bool all_nack = true;
    for (size_t i = 0; i < sizeof(s_bmp_addresses); ++i) {
        const esp_err_t err = i2c_master_probe(s_i2c_bus, s_bmp_addresses[i], 200);
        ESP_LOGW(TAG, "I2C probe 100 kHz addr=0x%02X: %s", s_bmp_addresses[i],
                 err == ESP_ERR_NOT_FOUND ? "NACK" : esp_err_to_name(err));
        if (err != ESP_ERR_NOT_FOUND) all_nack = false;
    }
    return all_nack ? ESP_ERR_NOT_FOUND : read_err;
}

static esp_err_t bmp_init(void)
{
    if (!s_i2c_bus) {
        const i2c_master_bus_config_t bus_cfg = {
            .i2c_port = BMP_I2C_PORT,
            .sda_io_num = BMP_SDA_GPIO,
            .scl_io_num = BMP_SCL_GPIO,
            .clk_source = I2C_CLK_SRC_DEFAULT,
            .glitch_ignore_cnt = 7,
            .flags.enable_internal_pullup = true,
        };
        ESP_RETURN_ON_ERROR(i2c_new_master_bus(&bus_cfg, &s_i2c_bus), TAG, "I2C bus");
        ESP_LOGI(TAG, "I2C bus configured: SDA=GPIO%d SCL=GPIO%d",
                 BMP_SDA_GPIO, BMP_SCL_GPIO);
    }

    // i2c_master_probe() in ESP-IDF 5.5 always uses 100 kHz internally.
    // Read the chip ID through configured 50 kHz device handles instead.
    // Keep both handles and retry both addresses after a sensor disconnect.
    for (size_t i = 0; i < sizeof(s_bmp_addresses); ++i) {
        if (!s_bmp_candidates[i]) {
            const i2c_device_config_t device_cfg = {
                .dev_addr_length = I2C_ADDR_BIT_LEN_7,
                .device_address = s_bmp_addresses[i],
                .scl_speed_hz = BMP_I2C_FREQ_HZ,
            };
            ESP_RETURN_ON_ERROR(
                i2c_master_bus_add_device(s_i2c_bus, &device_cfg, &s_bmp_candidates[i]),
                TAG, "BMP280 I2C candidate");
        }
    }

    s_bmp_dev = NULL;
    esp_err_t last_error = ESP_ERR_NOT_FOUND;
    bool needs_recovery = false;
    bool saw_other_chip = false;
    const uint8_t id_register = 0xD0;
    for (size_t i = 0; i < sizeof(s_bmp_addresses); ++i) {
        uint8_t chip_id = 0;
        esp_err_t err = i2c_master_transmit_receive(
            s_bmp_candidates[i], &id_register, 1, &chip_id, 1, 200);
        if (err == ESP_OK) {
            ESP_LOGI(TAG, "I2C addr=0x%02X chip_id=0x%02X", s_bmp_addresses[i], chip_id);
            if (chip_id == 0x58) {
                s_bmp_dev = s_bmp_candidates[i];
                ESP_LOGI(TAG, "BMP280 detected at 0x%02X (%d Hz)",
                         s_bmp_addresses[i], BMP_I2C_FREQ_HZ);
                break;
            }
            if (chip_id == 0x60) {
                ESP_LOGE(TAG, "Chip ID 0x60 is BME280, not BMP280");
            } else {
                ESP_LOGE(TAG, "Unsupported chip ID 0x%02X at 0x%02X",
                         chip_id, s_bmp_addresses[i]);
            }
            saw_other_chip = true;
        } else {
            ESP_LOGW(TAG, "BMP280 read-id addr=0x%02X: %s",
                     s_bmp_addresses[i], esp_err_to_name(err));
            if (err == ESP_ERR_TIMEOUT || err == ESP_ERR_INVALID_STATE) needs_recovery = true;
            last_error = err;
        }
    }

    if (!s_bmp_dev) {
        if (saw_other_chip) return ESP_ERR_INVALID_RESPONSE;
        return needs_recovery ? bmp_recover_bus(last_error) : last_error;
    }

    uint8_t calib[24];
    ESP_RETURN_ON_ERROR(bmp_read(0x88, calib, sizeof(calib)), TAG, "BMP280 calibration");
    s_dig_t1 = uint16_le(calib);
    s_dig_t2 = (int16_t)uint16_le(calib + 2);
    s_dig_t3 = (int16_t)uint16_le(calib + 4);
    if (s_dig_t1 == 0 || s_dig_t1 == UINT16_MAX) {
        return ESP_ERR_INVALID_RESPONSE;
    }
    s_pressure_calibration.p1 = uint16_le(calib + 6);
    s_pressure_calibration.p2 = (int16_t)uint16_le(calib + 8);
    s_pressure_calibration.p3 = (int16_t)uint16_le(calib + 10);
    s_pressure_calibration.p4 = (int16_t)uint16_le(calib + 12);
    s_pressure_calibration.p5 = (int16_t)uint16_le(calib + 14);
    s_pressure_calibration.p6 = (int16_t)uint16_le(calib + 16);
    s_pressure_calibration.p7 = (int16_t)uint16_le(calib + 18);
    s_pressure_calibration.p8 = (int16_t)uint16_le(calib + 20);
    s_pressure_calibration.p9 = (int16_t)uint16_le(calib + 22);

    // Standby 1000 ms; IIR filter off; default SPI disabled.
    ESP_RETURN_ON_ERROR(bmp_write(0xF5, 0xA0), TAG, "BMP280 config");
    // Temperature and pressure x1, normal mode.
    ESP_RETURN_ON_ERROR(bmp_write(0xF4, 0x27), TAG, "BMP280 normal mode");
    return ESP_OK;
}

static int32_t bmp_adc20(const uint8_t *bytes)
{
    return ((int32_t)bytes[0] << 12) | ((int32_t)bytes[1] << 4) | (bytes[2] >> 4);
}

static float bmp_pressure_hpa(int32_t adc, int64_t t_fine)
{
    if (adc == 0x80000 || s_pressure_calibration.p1 == 0 ||
        s_pressure_calibration.p1 == UINT16_MAX) {
        return NAN;
    }

    // Bosch BMP280 floating-point pressure compensation, with the same sample's t_fine.
    const double delta = (double)t_fine / 2.0 - 64000.0;
    const double delta_sq = delta * delta;
    const double offset =
        (delta_sq * s_pressure_calibration.p6 / 32768.0 + delta * s_pressure_calibration.p5 * 2.0) / 4.0 +
        s_pressure_calibration.p4 * 65536.0;
    const double gain_adjustment =
        (s_pressure_calibration.p3 * delta_sq / 524288.0 + s_pressure_calibration.p2 * delta) / 524288.0;
    const double gain = (1.0 + gain_adjustment / 32768.0) * s_pressure_calibration.p1;
    if (gain <= 0.0) return NAN;

    const double pa = ((1048576.0 - adc) - offset / 4096.0) * 6250.0 / gain;
    const double correction = (s_pressure_calibration.p9 * pa * pa / 2147483648.0 +
                               s_pressure_calibration.p8 * pa / 32768.0 +
                               s_pressure_calibration.p7) / 16.0;
    const double hpa = (pa + correction) / 100.0;
    return hpa >= 300.0 && hpa <= 1100.0 ? (float)hpa : NAN;
}

static esp_err_t bmp_read_measurements(float *temp_c, float *pressure_hpa)
{
    uint8_t raw[6];
    ESP_RETURN_ON_ERROR(bmp_read(0xF7, raw, sizeof(raw)), TAG, "BMP280 pressure/temperature read");

    const int32_t adc_t = bmp_adc20(raw + 3);
    if (adc_t == 0x80000) return ESP_ERR_INVALID_RESPONSE;

    // Bosch BMP280 integer temperature compensation, result in 0.01 degrees C.
    const int64_t v1 = (((adc_t >> 3) - 2 * (int64_t)s_dig_t1) * s_dig_t2) >> 11;
    const int64_t x = (adc_t >> 4) - (int64_t)s_dig_t1;
    const int64_t v2 = (((x * x) >> 12) * s_dig_t3) >> 14;
    const int64_t t_fine = v1 + v2;
    *temp_c = (float)((t_fine * 5 + 128) >> 8) / 100.0f;

    // If sensor reading cannot be trusted, switch to failsafe full speed.
    if (*temp_c < -15.0f || *temp_c > 85.0f) return ESP_ERR_INVALID_RESPONSE;
    *pressure_hpa = bmp_pressure_hpa(bmp_adc20(raw), t_fine);
    return ESP_OK;
}

static uint8_t aht_crc(const uint8_t *bytes, size_t len)
{
    uint8_t crc = 0xFF;
    for (size_t i = 0; i < len; ++i) {
        crc ^= bytes[i];
        for (int bit = 0; bit < 8; ++bit) {
            crc = (uint8_t)((crc << 1) ^ ((crc & 0x80) ? 0x31 : 0));
        }
    }
    return crc;
}

static esp_err_t aht_read_humidity(float *humidity)
{
    if (!s_aht_dev) {
        const i2c_device_config_t device_cfg = {
            .dev_addr_length = I2C_ADDR_BIT_LEN_7,
            .device_address = AHT_I2C_ADDR,
            .scl_speed_hz = BMP_I2C_FREQ_HZ,
        };
        const esp_err_t err = i2c_master_bus_add_device(s_i2c_bus, &device_cfg, &s_aht_dev);
        if (err != ESP_OK) return err;
    }

    uint8_t status;
    esp_err_t err = i2c_master_receive(s_aht_dev, &status, 1, 100);
    if (err != ESP_OK) return err;
    if (status & AHT_STATUS_BUSY) return ESP_ERR_TIMEOUT;
    if (!(status & AHT_STATUS_CALIBRATED)) {
        const uint8_t init[] = {0xBE, 0x08, 0x00};
        err = i2c_master_transmit(s_aht_dev, init, sizeof(init), 100);
        if (err != ESP_OK) return err;
        vTaskDelay(pdMS_TO_TICKS(20));
    }

    const uint8_t trigger[] = {0xAC, 0x33, 0x00};
    err = i2c_master_transmit(s_aht_dev, trigger, sizeof(trigger), 100);
    if (err != ESP_OK) return err;
    vTaskDelay(pdMS_TO_TICKS(AHT_MEASUREMENT_MS));

    uint8_t data[7];
    err = i2c_master_receive(s_aht_dev, data, sizeof(data), 100);
    if (err != ESP_OK) return err;
    if (data[0] & AHT_STATUS_BUSY) return ESP_ERR_TIMEOUT;
    if (!(data[0] & AHT_STATUS_CALIBRATED) || aht_crc(data, 6) != data[6]) {
        return ESP_ERR_INVALID_RESPONSE;
    }

    const uint32_t humidity_raw = ((uint32_t)data[1] << 12) | ((uint32_t)data[2] << 4) | (data[3] >> 4);
    *humidity = (float)humidity_raw * (100.0f / 1048576.0f);
    return ESP_OK;
}

static void update_readings(float temperature, float pressure)
{
    static esp_err_t previous_aht_error = ESP_ERR_NOT_FINISHED;
    control_box_readings_t readings = {temperature, NAN, pressure};
    const esp_err_t err = s_i2c_bus ? aht_read_humidity(&readings.humidity_percent) : ESP_ERR_INVALID_STATE;
    if (err != previous_aht_error) {
        if (err == ESP_OK) {
            ESP_LOGI(TAG, "AHT20 humidity reporting active at 0x%02X", AHT_I2C_ADDR);
        } else {
            ESP_LOGW(TAG, "AHT20 humidity unavailable: %s", esp_err_to_name(err));
        }
        previous_aht_error = err;
    }

    portENTER_CRITICAL(&s_readings_lock);
    s_readings = readings;
    portEXIT_CRITICAL(&s_readings_lock);
}

control_box_readings_t fan_bmp280_get_readings(void)
{
    portENTER_CRITICAL(&s_readings_lock);
    const control_box_readings_t result = s_readings;
    portEXIT_CRITICAL(&s_readings_lock);
    return result;
}

static int target_duty(float temp_c, bool *running)
{
    if (!*running && temp_c >= FAN_ON_TEMP_C) *running = true;
    if (*running && temp_c <= FAN_OFF_TEMP_C) *running = false;
    if (!*running) return 0;

    if (temp_c >= FAN_FULL_TEMP_C) return 100;
    if (temp_c <= FAN_ON_TEMP_C) return FAN_MIN_DUTY_PERCENT;

    const float fraction = (temp_c - FAN_ON_TEMP_C) / (FAN_FULL_TEMP_C - FAN_ON_TEMP_C);
    return FAN_MIN_DUTY_PERCENT + (int)(fraction * (100 - FAN_MIN_DUTY_PERCENT) + 0.5f);
}

static int move_toward(int current, int target, int step)
{
    if (current < target) return (current + step < target) ? current + step : target;
    if (current > target) return (current - step > target) ? current - step : target;
    return target;
}

static void fan_task(void *arg)
{
    (void)arg;
    float filtered_c = 0;
    bool has_temp = false;
    bool running = false;
    bool sensor_ready = false;
    int duty = 100;
    unsigned log_counter = 0;

    while (true) {
        if (!sensor_ready) {
            // Sensor may be plugged in later. Remain at 100% until ready.
            esp_err_t err = bmp_init();
            if (err != ESP_OK) {
                ESP_LOGW(TAG, "BMP280 unavailable (%s): fan 100%%", esp_err_to_name(err));
                (void)fan_set_duty(100);
                duty = 100;
                has_temp = false;
                update_readings(NAN, NAN);
                vTaskDelay(pdMS_TO_TICKS(SENSOR_RETRY_MS));
                continue;
            }
            sensor_ready = true;
            ESP_LOGI(TAG, "BMP280 initialized; thermostat active");
            vTaskDelay(pdMS_TO_TICKS(1500));
        }

        float temp_c;
        float pressure_hpa;
        esp_err_t err = bmp_read_measurements(&temp_c, &pressure_hpa);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "Temperature read failed (%s): fan 100%%", esp_err_to_name(err));
            (void)fan_set_duty(100);
            duty = 100;
            has_temp = false;
            sensor_ready = false;
            update_readings(NAN, NAN);
            vTaskDelay(pdMS_TO_TICKS(SENSOR_RETRY_MS));
            continue;
        }

        if (!has_temp) {
            filtered_c = temp_c;
            has_temp = true;
        } else {
            filtered_c += TEMP_FILTER_ALPHA * (temp_c - filtered_c);
        }

        int target = target_duty(filtered_c, &running);
        // Bypass smoothing for urgent cooling on a sudden temperature spike.
        if (temp_c >= FAN_FULL_TEMP_C) {
            running = true;
            target = 100;
        }
        if (target > 0 && duty == 0) {
            // Kick-start the 3-pin fan at 100% to avoid a stalled rotor.
            (void)fan_set_duty(100);
            vTaskDelay(pdMS_TO_TICKS(FAN_START_KICK_MS));
            duty = 100;
        }

        if (target == 0 || target == 100) {
            // Immediate stop below the off threshold or full cooling at high temperature.
            duty = target;
        } else {
            duty = move_toward(duty, target, FAN_STEP_PERCENT);
        }

        err = fan_set_duty(duty);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "PWM update failed: %s", esp_err_to_name(err));
            (void)fan_set_duty(100);
            duty = 100;
        }

        if ((log_counter++ % 5) == 0) {
            ESP_LOGI(TAG, "BMP280 raw=%.2f C filtered=%.2f C fan duty=%d%% target=%d%%",
                     temp_c, filtered_c, duty, target);
        }
        update_readings(temp_c, pressure_hpa);
        vTaskDelay(pdMS_TO_TICKS(SENSOR_POLL_MS));
    }
}

esp_err_t fan_bmp280_start(void)
{
    if (s_started) return ESP_ERR_INVALID_STATE;
    if (!s_pwm_generator) {
        const esp_err_t err = fan_pwm_init();
        if (err != ESP_OK) {
            if (fan_gpio_full_speed() == ESP_OK) {
                ESP_LOGW(TAG, "MCPWM unavailable: fan forced to 100%% via GPIO");
            }
            return err;
        }
    }
    if (xTaskCreate(fan_task, "fan_bmp280", 4096, NULL, 5, NULL) != pdPASS) {
        ESP_LOGE(TAG, "Cannot create task: fan remains 100%%");
        return ESP_ERR_NO_MEM;
    }
    s_started = true;
    return ESP_OK;
}
