#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

#include <driver/ledc.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include <button_gpio.h>
#include <device.h>
#include <esp_matter.h>

#include "app_priv.h"

using namespace chip::app::Clusters;
using namespace esp_matter;

namespace {

constexpr ledc_mode_t PWM_SPEED_MODE = LEDC_LOW_SPEED_MODE;
constexpr ledc_timer_t PWM_TIMER = LEDC_TIMER_0;
constexpr ledc_timer_bit_t PWM_RESOLUTION = LEDC_TIMER_8_BIT;
constexpr uint32_t PWM_FREQUENCY_HZ = 5000;

constexpr std::array<gpio_num_t, LIGHT_COUNT> PWM_GPIOS = {
    GPIO_NUM_32,
    GPIO_NUM_33,
    GPIO_NUM_25,
    GPIO_NUM_26,
    GPIO_NUM_27,
    GPIO_NUM_14,
    GPIO_NUM_22,
    GPIO_NUM_23,
};

constexpr std::array<ledc_channel_t, LIGHT_COUNT> PWM_CHANNELS = {
    LEDC_CHANNEL_0,
    LEDC_CHANNEL_1,
    LEDC_CHANNEL_2,
    LEDC_CHANNEL_3,
    LEDC_CHANNEL_4,
    LEDC_CHANNEL_5,
    LEDC_CHANNEL_6,
    LEDC_CHANNEL_7,
};

enum class fade_reason_t : uint8_t {
    none,
    power_on,
    power_off,
    brightness,
};

const char *TAG = "shelf_driver";
bool pwm_timer_initialized = false;
TaskHandle_t fade_task_handle = nullptr;
portMUX_TYPE fade_state_lock = portMUX_INITIALIZER_UNLOCKED;

struct pwm_light_driver_t {
    std::size_t light_index = 0;
    gpio_num_t gpio = GPIO_NUM_NC;
    ledc_channel_t channel = LEDC_CHANNEL_0;
    uint16_t endpoint_id = 0;

    bool power = DEFAULT_POWER;
    uint8_t matter_level = DEFAULT_BRIGHTNESS;

    uint32_t current_pwm = 0;
    uint32_t start_pwm = 0;
    uint32_t target_pwm = 0;
    int64_t transition_started_us = 0;
    uint32_t transition_duration_ms = 0;
    bool transition_active = false;
    fade_reason_t fade_reason = fade_reason_t::none;
};

std::array<pwm_light_driver_t *, LIGHT_COUNT> light_drivers = {};

bool get_endpoint_power(uint16_t endpoint_id, bool *power);
bool get_endpoint_level(uint16_t endpoint_id, uint8_t *level);

uint32_t matter_level_to_pwm(uint8_t matter_level)
{
    const uint32_t constrained =
        std::min<uint32_t>(matter_level, MATTER_BRIGHTNESS_MAX);

    return (constrained * PWM_BRIGHTNESS_MAX +
            MATTER_BRIGHTNESS_MAX / 2) /
           MATTER_BRIGHTNESS_MAX;
}

const char *fade_reason_to_string(fade_reason_t reason)
{
    switch (reason) {
    case fade_reason_t::power_on:
        return "power-on";
    case fade_reason_t::power_off:
        return "power-off";
    case fade_reason_t::brightness:
        return "brightness";
    default:
        return "none";
    }
}

esp_err_t initialize_pwm_timer()
{
    if (pwm_timer_initialized) {
        return ESP_OK;
    }

    ledc_timer_config_t timer_config = {};
    timer_config.speed_mode = PWM_SPEED_MODE;
    timer_config.duty_resolution = PWM_RESOLUTION;
    timer_config.timer_num = PWM_TIMER;
    timer_config.freq_hz = PWM_FREQUENCY_HZ;
    timer_config.clk_cfg = LEDC_AUTO_CLK;

    const esp_err_t err = ledc_timer_config(&timer_config);

    if (err == ESP_OK) {
        pwm_timer_initialized = true;
    }

    return err;
}

esp_err_t write_pwm(
    const pwm_light_driver_t *driver,
    uint32_t duty
)
{
    esp_err_t err = ledc_set_duty(
        PWM_SPEED_MODE,
        driver->channel,
        duty
    );

    if (err != ESP_OK) {
        return err;
    }

    return ledc_update_duty(PWM_SPEED_MODE, driver->channel);
}

void schedule_fade_locked(
    pwm_light_driver_t *driver,
    uint32_t target_pwm,
    uint32_t duration_ms,
    fade_reason_t reason
)
{
    target_pwm = std::min<uint32_t>(target_pwm, PWM_BRIGHTNESS_MAX);

    driver->start_pwm = driver->current_pwm;
    driver->target_pwm = target_pwm;
    driver->transition_started_us = esp_timer_get_time();
    driver->transition_duration_ms = duration_ms;
    driver->fade_reason = reason;
    driver->transition_active =
        duration_ms > 0 && driver->current_pwm != target_pwm;

    if (!driver->transition_active) {
        driver->current_pwm = target_pwm;
        driver->fade_reason = fade_reason_t::none;
    }
}

void schedule_fade(
    pwm_light_driver_t *driver,
    uint32_t target_pwm,
    uint32_t duration_ms,
    fade_reason_t reason
)
{
    uint32_t start_pwm = 0;
    bool active = false;

    portENTER_CRITICAL(&fade_state_lock);
    if (reason == fade_reason_t::brightness &&
        driver->transition_active &&
        driver->fade_reason == fade_reason_t::power_on) {
        driver->target_pwm = std::min<uint32_t>(target_pwm, PWM_BRIGHTNESS_MAX);
        portEXIT_CRITICAL(&fade_state_lock);

        ESP_LOGI(
            TAG,
            "Shelf %u power-on target updated to PWM %lu",
            static_cast<unsigned>(driver->light_index + 1),
            static_cast<unsigned long>(target_pwm)
        );
        return;
    }
    schedule_fade_locked(driver, target_pwm, duration_ms, reason);
    start_pwm = driver->start_pwm;
    active = driver->transition_active;
    portEXIT_CRITICAL(&fade_state_lock);

    ESP_LOGI(
        TAG,
        "Shelf %u fade: %s PWM %lu -> %lu in %lu ms%s",
        static_cast<unsigned>(driver->light_index + 1),
        fade_reason_to_string(reason),
        static_cast<unsigned long>(start_pwm),
        static_cast<unsigned long>(target_pwm),
        static_cast<unsigned long>(duration_ms),
        active ? "" : " (already at target)"
    );

    if (!active) {
        const esp_err_t err = write_pwm(driver, target_pwm);

        if (err != ESP_OK) {
            ESP_LOGE(
                TAG,
                "Shelf %u immediate PWM update failed: %s",
                static_cast<unsigned>(driver->light_index + 1),
                esp_err_to_name(err)
            );
        }
    }
}

esp_err_t set_power(
    pwm_light_driver_t *driver,
    const esp_matter_attr_val_t *val
)
{
    const bool previous_power = driver->power;
    driver->power = val->val.b;

    // Read the Matter level when turning on instead of trusting only
    // the cached copy. Apple Home may update OnOff and CurrentLevel
    // in different orders.
    if (driver->power) {
        uint8_t endpoint_level = driver->matter_level;

        if (get_endpoint_level(driver->endpoint_id, &endpoint_level)) {
            driver->matter_level = endpoint_level;
        }
    }

    const uint32_t target_pwm = driver->power
        ? matter_level_to_pwm(driver->matter_level)
        : 0;

    ESP_LOGI(
        TAG,
        "Shelf %u power callback: endpoint=%u GPIO=%d channel=%d "
        "power=%s cached_level=%u target_pwm=%lu",
        static_cast<unsigned>(driver->light_index + 1),
        driver->endpoint_id,
        static_cast<int>(driver->gpio),
        static_cast<int>(driver->channel),
        driver->power ? "ON" : "OFF",
        driver->matter_level,
        static_cast<unsigned long>(target_pwm)
    );

    if (driver->power == previous_power) {
        return ESP_OK;
    }

    schedule_fade(
        driver,
        target_pwm,
        POWER_FADE_DURATION_MS,
        driver->power
            ? fade_reason_t::power_on
            : fade_reason_t::power_off
    );

    return ESP_OK;
}

esp_err_t set_brightness(
    pwm_light_driver_t *driver,
    const esp_matter_attr_val_t *val
)
{
    driver->matter_level =
        std::min<uint8_t>(val->val.u8, MATTER_BRIGHTNESS_MAX);

    // Use the authoritative Matter OnOff attribute. Keeping only a local
    // bool can get out of sync when a controller sends compound LevelControl
    // commands or restores attributes after reconnect.
    bool endpoint_power = driver->power;

    if (get_endpoint_power(driver->endpoint_id, &endpoint_power)) {
        driver->power = endpoint_power;
    }

    const uint32_t target_pwm =
        matter_level_to_pwm(driver->matter_level);

    ESP_LOGI(
        TAG,
        "Shelf %u level callback: endpoint=%u GPIO=%d channel=%d "
        "level=%u power=%s target_pwm=%lu",
        static_cast<unsigned>(driver->light_index + 1),
        driver->endpoint_id,
        static_cast<int>(driver->gpio),
        static_cast<int>(driver->channel),
        driver->matter_level,
        driver->power ? "ON" : "OFF",
        static_cast<unsigned long>(target_pwm)
    );

    if (!driver->power) {
        ESP_LOGI(
            TAG,
            "Shelf %u stored brightness=%u while off",
            static_cast<unsigned>(driver->light_index + 1),
            driver->matter_level
        );
        return ESP_OK;
    }

    schedule_fade(
        driver,
        target_pwm,
        BRIGHTNESS_FADE_DURATION_MS,
        fade_reason_t::brightness
    );

    return ESP_OK;
}

bool get_endpoint_power(uint16_t endpoint_id, bool *power)
{
    if (endpoint_id == 0 || power == nullptr) {
        return false;
    }

    attribute_t *attribute = attribute::get(
        endpoint_id,
        OnOff::Id,
        OnOff::Attributes::OnOff::Id
    );

    if (attribute == nullptr) {
        return false;
    }

    esp_matter_attr_val_t value;

    if (attribute::get_val(attribute, &value) != ESP_OK) {
        return false;
    }

    *power = value.val.b;
    return true;
}

bool get_endpoint_level(uint16_t endpoint_id, uint8_t *level)
{
    if (endpoint_id == 0 || level == nullptr) {
        return false;
    }

    attribute_t *attribute = attribute::get(
        endpoint_id,
        LevelControl::Id,
        LevelControl::Attributes::CurrentLevel::Id
    );

    if (attribute == nullptr) {
        return false;
    }

    esp_matter_attr_val_t value;

    if (attribute::get_val(attribute, &value) != ESP_OK) {
        return false;
    }

    *level = std::min<uint8_t>(
        value.val.u8,
        MATTER_BRIGHTNESS_MAX
    );

    return true;
}

void set_all_endpoints_power(bool power)
{
    for (const uint16_t endpoint_id : light_endpoint_ids) {
        if (endpoint_id == 0) {
            continue;
        }

        esp_matter_attr_val_t value = esp_matter_bool(power);

        const esp_err_t err = attribute::update(
            endpoint_id,
            OnOff::Id,
            OnOff::Attributes::OnOff::Id,
            &value
        );

        if (err != ESP_OK) {
            ESP_LOGE(
                TAG,
                "Failed to set endpoint %u power: %s",
                endpoint_id,
                esp_err_to_name(err)
            );
        }
    }
}

void button_toggle_cb(void *, void *)
{
    bool any_light_on = false;

    for (const uint16_t endpoint_id : light_endpoint_ids) {
        bool power = false;

        if (get_endpoint_power(endpoint_id, &power) && power) {
            any_light_on = true;
            break;
        }
    }

    const bool target_power = !any_light_on;

    ESP_LOGI(
        TAG,
        "BOOT short press: setting all shelves %s",
        target_power ? "ON" : "OFF"
    );

    set_all_endpoints_power(target_power);
}

void fade_task(void *)
{
    while (true) {
        for (pwm_light_driver_t *driver : light_drivers) {
            if (driver == nullptr) {
                continue;
            }

            bool write_required = false;
            bool completed = false;
            uint32_t next_pwm = 0;
            fade_reason_t completed_reason = fade_reason_t::none;

            portENTER_CRITICAL(&fade_state_lock);

            if (driver->transition_active) {
                const int64_t elapsed_us =
                    esp_timer_get_time() - driver->transition_started_us;
                const int64_t duration_us =
                    static_cast<int64_t>(
                        driver->transition_duration_ms
                    ) * 1000;

                if (elapsed_us >= duration_us || duration_us <= 0) {
                    next_pwm = driver->target_pwm;
                    driver->transition_active = false;
                    completed = true;
                    completed_reason = driver->fade_reason;
                    driver->fade_reason = fade_reason_t::none;
                } else {
                    const float progress =
                        static_cast<float>(elapsed_us) /
                        static_cast<float>(duration_us);
                    const float eased =
                        progress * progress * (3.0f - 2.0f * progress);
                    const float delta =
                        static_cast<float>(
                            static_cast<int32_t>(driver->target_pwm) -
                            static_cast<int32_t>(driver->start_pwm)
                        );

                    next_pwm = static_cast<uint32_t>(std::lround(
                        static_cast<float>(driver->start_pwm) +
                        delta * eased
                    ));
                }

                next_pwm =
                    std::min<uint32_t>(next_pwm, PWM_BRIGHTNESS_MAX);

                if (next_pwm != driver->current_pwm) {
                    driver->current_pwm = next_pwm;
                    write_required = true;
                }
            }

            portEXIT_CRITICAL(&fade_state_lock);

            if (write_required) {
                const esp_err_t err = write_pwm(driver, next_pwm);

                if (err != ESP_OK) {
                    ESP_LOGE(
                        TAG,
                        "Shelf %u PWM update failed: %s",
                        static_cast<unsigned>(driver->light_index + 1),
                        esp_err_to_name(err)
                    );
                }
            }

            if (completed) {
                ESP_LOGI(
                    TAG,
                    "Shelf %u fade complete: %s, PWM=%lu",
                    static_cast<unsigned>(driver->light_index + 1),
                    fade_reason_to_string(completed_reason),
                    static_cast<unsigned long>(next_pwm)
                );
            }
        }

        vTaskDelay(pdMS_TO_TICKS(FADE_UPDATE_INTERVAL_MS));
    }
}

} // namespace

void app_driver_light_bind_endpoint(
    app_driver_handle_t driver_handle,
    uint16_t endpoint_id
)
{
    auto *driver = static_cast<pwm_light_driver_t *>(driver_handle);

    if (driver != nullptr) {
        driver->endpoint_id = endpoint_id;
    }
}

esp_err_t app_driver_attribute_update(
    app_driver_handle_t driver_handle,
    uint16_t endpoint_id,
    uint32_t cluster_id,
    uint32_t attribute_id,
    esp_matter_attr_val_t *val
)
{
    if (driver_handle == nullptr || val == nullptr) {
        return ESP_ERR_INVALID_ARG;
    }

    auto *driver = static_cast<pwm_light_driver_t *>(driver_handle);

    ESP_LOGD(
        TAG,
        "Attribute callback: shelf=%u endpoint=%u expected=%u "
        "cluster=0x%08lx attribute=0x%08lx GPIO=%d channel=%d",
        static_cast<unsigned>(driver->light_index + 1),
        endpoint_id,
        driver->endpoint_id,
        static_cast<unsigned long>(cluster_id),
        static_cast<unsigned long>(attribute_id),
        static_cast<int>(driver->gpio),
        static_cast<int>(driver->channel)
    );

    if (driver->endpoint_id != endpoint_id) {
        ESP_LOGW(
            TAG,
            "Ignoring callback for endpoint %u on shelf %u (expected %u)",
            endpoint_id,
            static_cast<unsigned>(driver->light_index + 1),
            driver->endpoint_id
        );
        return ESP_OK;
    }

    if (cluster_id == OnOff::Id &&
        attribute_id == OnOff::Attributes::OnOff::Id) {
        return set_power(driver, val);
    }

    if (cluster_id == LevelControl::Id &&
        attribute_id == LevelControl::Attributes::CurrentLevel::Id) {
        return set_brightness(driver, val);
    }

    return ESP_OK;
}

esp_err_t app_driver_light_set_defaults(uint16_t endpoint_id)
{
    auto *driver = static_cast<pwm_light_driver_t *>(
        endpoint::get_priv_data(endpoint_id)
    );

    if (driver == nullptr) {
        return ESP_ERR_INVALID_STATE;
    }

    esp_matter_attr_val_t value;

    attribute_t *level_attribute = attribute::get(
        endpoint_id,
        LevelControl::Id,
        LevelControl::Attributes::CurrentLevel::Id
    );

    if (level_attribute == nullptr ||
        attribute::get_val(level_attribute, &value) != ESP_OK) {
        return ESP_FAIL;
    }

    esp_err_t err = set_brightness(driver, &value);

    attribute_t *power_attribute = attribute::get(
        endpoint_id,
        OnOff::Id,
        OnOff::Attributes::OnOff::Id
    );

    if (power_attribute == nullptr ||
        attribute::get_val(power_attribute, &value) != ESP_OK) {
        return ESP_FAIL;
    }

    const esp_err_t power_err = set_power(driver, &value);

    if (err == ESP_OK) {
        err = power_err;
    }

    return err;
}

app_driver_handle_t app_driver_light_init(std::size_t light_index)
{
    if (light_index >= LIGHT_COUNT) {
        ESP_LOGE(
            TAG,
            "Invalid light index: %u",
            static_cast<unsigned>(light_index)
        );
        return nullptr;
    }

    esp_err_t err = initialize_pwm_timer();

    if (err != ESP_OK) {
        ESP_LOGE(
            TAG,
            "LEDC timer initialization failed: %s",
            esp_err_to_name(err)
        );
        return nullptr;
    }

    auto *driver = new pwm_light_driver_t();

    if (driver == nullptr) {
        ESP_LOGE(TAG, "Failed to allocate PWM driver");
        return nullptr;
    }

    driver->light_index = light_index;
    driver->gpio = PWM_GPIOS[light_index];
    driver->channel = PWM_CHANNELS[light_index];

    ledc_channel_config_t channel_config = {};
    channel_config.gpio_num = driver->gpio;
    channel_config.speed_mode = PWM_SPEED_MODE;
    channel_config.channel = driver->channel;
    channel_config.intr_type = LEDC_INTR_DISABLE;
    channel_config.timer_sel = PWM_TIMER;
    channel_config.duty = 0;
    channel_config.hpoint = 0;
    channel_config.flags.output_invert = 0;

    err = ledc_channel_config(&channel_config);

    if (err != ESP_OK) {
        ESP_LOGE(
            TAG,
            "LEDC channel initialization failed for shelf %u GPIO%d: %s",
            static_cast<unsigned>(light_index + 1),
            static_cast<int>(driver->gpio),
            esp_err_to_name(err)
        );
        delete driver;
        return nullptr;
    }

    light_drivers[light_index] = driver;

    ESP_LOGI(
        TAG,
        "Shelf %u PWM initialized: GPIO%d channel=%d %lu Hz 8-bit",
        static_cast<unsigned>(light_index + 1),
        static_cast<int>(driver->gpio),
        static_cast<int>(driver->channel),
        static_cast<unsigned long>(PWM_FREQUENCY_HZ)
    );

    return driver;
}

esp_err_t app_driver_fade_task_start()
{
    if (fade_task_handle != nullptr) {
        return ESP_OK;
    }

    const BaseType_t result = xTaskCreate(
        fade_task,
        "shelf_fade",
        4096,
        nullptr,
        3,
        &fade_task_handle
    );

    if (result != pdPASS) {
        fade_task_handle = nullptr;
        return ESP_ERR_NO_MEM;
    }

    ESP_LOGI(
        TAG,
        "Fade task started: power=%lu ms brightness=%lu ms tick=%lu ms",
        static_cast<unsigned long>(POWER_FADE_DURATION_MS),
        static_cast<unsigned long>(BRIGHTNESS_FADE_DURATION_MS),
        static_cast<unsigned long>(FADE_UPDATE_INTERVAL_MS)
    );

    return ESP_OK;
}

app_driver_handle_t app_driver_button_init()
{
    button_handle_t handle = nullptr;

    const button_config_t button_config = {};
    const button_gpio_config_t gpio_config =
        button_driver_get_config();

    esp_err_t err = iot_button_new_gpio_device(
        &button_config,
        &gpio_config,
        &handle
    );

    if (err != ESP_OK) {
        ESP_LOGE(
            TAG,
            "Failed to initialize BOOT button: %s",
            esp_err_to_name(err)
        );
        return nullptr;
    }

    iot_button_register_cb(
        handle,
        BUTTON_PRESS_DOWN,
        nullptr,
        button_toggle_cb,
        nullptr
    );

    return handle;
}
