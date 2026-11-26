#pragma once

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Start the BMP280-based fan controller.
 * GPIO13 drives a 3.3 V-compatible MOSFET control input (NOT the fan power pin).
 * BMP280: SDA GPIO21, SCL GPIO19, 3.3 V supply.
 * Call once from app_main(). Does not block Matter initialization.
 */
esp_err_t fan_bmp280_start(void);

typedef struct {
    float temperature_c;
    float humidity_percent;
    float pressure_hpa;
} control_box_readings_t;

/** Copy the latest readings. An unavailable measurement is represented by NaN. */
control_box_readings_t fan_bmp280_get_readings(void);

#ifdef __cplusplus
}
#endif
