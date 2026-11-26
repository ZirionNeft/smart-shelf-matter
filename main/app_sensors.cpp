#include <cmath>

#include <esp_log.h>
#include <esp_matter.h>

#include "app_priv.h"
#include "fan_bmp280.h"

namespace {

namespace clusters = chip::app::Clusters;
namespace endpoint = esp_matter::endpoint;

constexpr char TAG[] = "control_box";
constexpr char SENSOR_LOCATION[] = "Внутри блока управления";
constexpr uint8_t COMMON_LOCATION_NAMESPACE = 0x06;
constexpr uint8_t LOCATION_INSIDE = 0x02;

uint16_t temperature_endpoint = 0;
uint16_t humidity_endpoint = 0;
uint16_t pressure_endpoint = 0;

uint16_t register_sensor(esp_matter::endpoint_t *sensor, const char *name)
{
    if (!sensor) {
        ESP_LOGE(TAG, "%s endpoint could not be created", name);
        return 0;
    }

    const uint16_t id = endpoint::get_id(sensor);
    using SemanticTag = clusters::Descriptor::Structs::SemanticTagStruct::Type;
    const SemanticTag tag = {
        .namespaceID = COMMON_LOCATION_NAMESPACE,
        .tag = LOCATION_INSIDE,
        .label = chip::MakeOptional(chip::app::DataModel::Nullable<chip::CharSpan>(
            chip::CharSpan::fromCharString(SENSOR_LOCATION))),
    };
    // Install the tag before Matter starts, as Descriptor caches its list on first read.
    auto *descriptor = esp_matter::cluster::get(sensor, clusters::Descriptor::Id);
    const esp_err_t tag_error = endpoint::set_semantic_tags(sensor, &tag, 1);
    if (tag_error != ESP_OK ||
        esp_matter::cluster::descriptor::feature::tag_list::add(descriptor) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to set location for %s endpoint %u", name, id);
    }

    ESP_LOGI(TAG, "%s endpoint=%u (%s)", name, id, SENSOR_LOCATION);
    return id;
}

template <typename T>
nullable<T> measured_value(float value)
{
    if (std::isfinite(value)) {
        return nullable<T>(static_cast<T>(std::lround(value)));
    }
    return {};
}

void report(uint16_t id, uint32_t cluster, uint32_t attribute, esp_matter_attr_val_t value)
{
    if (id == 0) return;
    // Sensor reports bypass the light driver callbacks and use the SDK's Matter stack lock.
    const esp_err_t err = esp_matter::attribute::report(id, cluster, attribute, &value);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "Measurement report failed for endpoint %u: %s", id, esp_err_to_name(err));
    }
}

} // namespace

void app_sensors_create(esp_matter::node_t *node)
{
    endpoint::temperature_sensor::config_t temperature = {};
    temperature_endpoint = register_sensor(
        endpoint::temperature_sensor::create(node, &temperature, esp_matter::ENDPOINT_FLAG_NONE, nullptr),
        "BMP280 temperature");

    endpoint::humidity_sensor::config_t humidity = {};
    humidity_endpoint = register_sensor(
        endpoint::humidity_sensor::create(node, &humidity, esp_matter::ENDPOINT_FLAG_NONE, nullptr),
        "AHT20 humidity");

    endpoint::pressure_sensor::config_t pressure = {};
    pressure_endpoint = register_sensor(
        endpoint::pressure_sensor::create(node, &pressure, esp_matter::ENDPOINT_FLAG_NONE, nullptr),
        "BMP280 pressure");
}

void app_sensors_report()
{
    const control_box_readings_t readings = fan_bmp280_get_readings();
    report(temperature_endpoint, clusters::TemperatureMeasurement::Id,
           clusters::TemperatureMeasurement::Attributes::MeasuredValue::Id,
           esp_matter_nullable_int16(measured_value<int16_t>(readings.temperature_c * 100.0f)));
    report(humidity_endpoint, clusters::RelativeHumidityMeasurement::Id,
           clusters::RelativeHumidityMeasurement::Attributes::MeasuredValue::Id,
           esp_matter_nullable_uint16(measured_value<uint16_t>(readings.humidity_percent * 100.0f)));
    // Pressure MeasuredValue is in 0.1 kPa, which is one hPa.
    report(pressure_endpoint, clusters::PressureMeasurement::Id,
           clusters::PressureMeasurement::Attributes::MeasuredValue::Id,
           esp_matter_nullable_int16(measured_value<int16_t>(readings.pressure_hpa)));
}
