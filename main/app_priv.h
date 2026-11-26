#pragma once

#include <cstddef>
#include <cstdint>

#include <esp_err.h>
#include <esp_matter.h>

#define MATTER_BRIGHTNESS_MAX 254
#define PWM_BRIGHTNESS_MAX 255

#define DEFAULT_POWER false
#define DEFAULT_BRIGHTNESS 128

// Fade timings can be adjusted without changing the Matter data model.
constexpr uint32_t POWER_FADE_DURATION_MS = 2000;
constexpr uint32_t BRIGHTNESS_FADE_DURATION_MS = 500;
constexpr uint32_t FADE_UPDATE_INTERVAL_MS = 10;

constexpr std::size_t LIGHT_COUNT = 8;

typedef void *app_driver_handle_t;

extern uint16_t light_endpoint_ids[LIGHT_COUNT];

app_driver_handle_t app_driver_light_init(std::size_t light_index);
app_driver_handle_t app_driver_button_init();

esp_err_t app_driver_fade_task_start();

void app_driver_light_bind_endpoint(
    app_driver_handle_t driver_handle,
    uint16_t endpoint_id
);

esp_err_t app_driver_attribute_update(
    app_driver_handle_t driver_handle,
    uint16_t endpoint_id,
    uint32_t cluster_id,
    uint32_t attribute_id,
    esp_matter_attr_val_t *val
);

esp_err_t app_driver_light_set_defaults(uint16_t endpoint_id);

void app_sensors_create(esp_matter::node_t *node);
void app_sensors_report();
