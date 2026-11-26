#include <array>
#include <cstddef>

#include <esp_err.h>
#include <esp_log.h>
#include <nvs_flash.h>

#include <esp_matter.h>
#include <esp_matter_console.h>

#include <app_reset.h>
#include <common_macros.h>

#include <app/server/CommissioningWindowManager.h>
#include <app/server/Server.h>

#include "app_priv.h"
#include "fan_bmp280.h"

using namespace chip::DeviceLayer;
using namespace chip::app::Clusters;
using namespace esp_matter;
using namespace esp_matter::attribute;
using namespace esp_matter::endpoint;

uint16_t light_endpoint_ids[LIGHT_COUNT] = {};

namespace {

const char *TAG = "smart_shelf";
constexpr auto COMMISSIONING_WINDOW_SECONDS = 300;

constexpr std::array<int, LIGHT_COUNT> LIGHT_GPIO_NUMBERS = {
    32,
    33,
    25,
    26,
    27,
    14,
    22,
    23,
};


void app_event_cb(const ChipDeviceEvent *event, intptr_t)
{
    switch (event->Type) {
    case DeviceEventType::kInterfaceIpAddressChanged:
        ESP_LOGI(TAG, "IP address changed");
        break;

    case DeviceEventType::kCommissioningSessionStarted:
        ESP_LOGI(TAG, "Commissioning session started");
        break;

    case DeviceEventType::kCommissioningComplete:
        ESP_LOGI(TAG, "Commissioning complete");
        break;

    case DeviceEventType::kFailSafeTimerExpired:
        ESP_LOGW(TAG, "Commissioning failed: fail-safe timer expired");
        break;

    case DeviceEventType::kBLEDeinitialized:
        ESP_LOGI(TAG, "BLE deinitialized and memory reclaimed");
        break;

    case DeviceEventType::kFabricRemoved: {
        const size_t fabric_count =
            chip::Server::GetInstance()
                .GetFabricTable()
                .FabricCount();

        ESP_LOGI(
            TAG,
            "Fabric removed; remaining fabrics: %u",
            static_cast<unsigned>(fabric_count)
        );

        if (fabric_count == 0) {
            auto &manager =
                chip::Server::GetInstance()
                    .GetCommissioningWindowManager();

            if (!manager.IsCommissioningWindowOpen()) {
                const auto timeout =
                    chip::System::Clock::Seconds16(
                        COMMISSIONING_WINDOW_SECONDS
                    );

                const CHIP_ERROR error =
                    manager.OpenBasicCommissioningWindow(
                        timeout,
                        chip::CommissioningWindowAdvertisement::
                            kDnssdOnly
                    );

                if (error != CHIP_NO_ERROR) {
                    ESP_LOGE(
                        TAG,
                        "Failed to reopen commissioning window: %"
                        CHIP_ERROR_FORMAT,
                        error.Format()
                    );
                }
            }
        }

        break;
    }

    default:
        break;
    }
}

esp_err_t identification_cb(
    identification::callback_type_t type,
    uint16_t endpoint_id,
    uint8_t effect_id,
    uint8_t effect_variant,
    void *
)
{
    ESP_LOGI(
        TAG,
        "Identify: type=%u endpoint=%u effect=%u variant=%u",
        type,
        endpoint_id,
        effect_id,
        effect_variant
    );

    return ESP_OK;
}

esp_err_t attribute_update_cb(
    attribute::callback_type_t type,
    uint16_t endpoint_id,
    uint32_t cluster_id,
    uint32_t attribute_id,
    esp_matter_attr_val_t *val,
    void *priv_data
)
{
    if (type != PRE_UPDATE) {
        return ESP_OK;
    }

    return app_driver_attribute_update(
        priv_data,
        endpoint_id,
        cluster_id,
        attribute_id,
        val
    );
}

void initialize_nvs()
{
    esp_err_t err = nvs_flash_init();

    if (err == ESP_ERR_NVS_NO_FREE_PAGES ||
        err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }

    ESP_ERROR_CHECK(err);
}

void configure_deferred_persistence(uint16_t endpoint_id)
{
    attribute_t *current_level_attribute = attribute::get(
        endpoint_id,
        LevelControl::Id,
        LevelControl::Attributes::CurrentLevel::Id
    );

    if (current_level_attribute != nullptr) {
        attribute::set_deferred_persistence(
            current_level_attribute
        );
    }
}

endpoint_t *create_light_endpoint(
    node_t *node,
    std::size_t light_index,
    app_driver_handle_t light_handle
)
{
    dimmable_light::config_t light_config = {};
    light_config.on_off.on_off = DEFAULT_POWER;
    light_config.on_off_lighting.start_up_on_off = nullptr;
    light_config.level_control.current_level = DEFAULT_BRIGHTNESS;
    light_config.level_control.on_level = DEFAULT_BRIGHTNESS;
    light_config.level_control_lighting.start_up_current_level =
        DEFAULT_BRIGHTNESS;

    endpoint_t *endpoint = dimmable_light::create(
        node,
        &light_config,
        ENDPOINT_FLAG_NONE,
        light_handle
    );

    if (endpoint == nullptr) {
        ESP_LOGE(
            TAG,
            "Failed to create endpoint for shelf %u",
            static_cast<unsigned>(light_index + 1)
        );
        return nullptr;
    }

    const uint16_t endpoint_id = endpoint::get_id(endpoint);
    light_endpoint_ids[light_index] = endpoint_id;
    app_driver_light_bind_endpoint(light_handle, endpoint_id);
    configure_deferred_persistence(endpoint_id);

    ESP_LOGI(
        TAG,
        "Shelf %u created: endpoint=%u PWM GPIO=%d",
        static_cast<unsigned>(light_index + 1),
        endpoint_id,
        LIGHT_GPIO_NUMBERS[light_index]
    );

    return endpoint;
}

} // namespace

extern "C" void app_main()
{
    initialize_nvs();

    // The fan controller uses GPIO13 and MCPWM; lighting stays on LEDC channels 0..7.
    // Fan starts at 100% until a valid BMP280 temperature is available.
    const esp_err_t fan_err = fan_bmp280_start();
    if (fan_err != ESP_OK) {
        ESP_LOGE(TAG, "Fan thermostat start failed: %s", esp_err_to_name(fan_err));
    }

    std::array<app_driver_handle_t, LIGHT_COUNT> light_handles = {};

    for (std::size_t i = 0; i < LIGHT_COUNT; ++i) {
        light_handles[i] = app_driver_light_init(i);

        ABORT_APP_ON_FAILURE(
            light_handles[i] != nullptr,
            ESP_LOGE(
                TAG,
                "Failed to initialize PWM for shelf %u",
                static_cast<unsigned>(i + 1)
            )
        );
    }

    ESP_ERROR_CHECK(app_driver_fade_task_start());

    app_driver_handle_t button_handle = app_driver_button_init();

    ABORT_APP_ON_FAILURE(
        button_handle != nullptr,
        ESP_LOGE(TAG, "Failed to initialize BOOT button")
    );

    // Long BOOT press performs Matter factory reset.
    app_reset_button_register(button_handle);

    node::config_t node_config;
    node_t *node = node::create(
        &node_config,
        attribute_update_cb,
        identification_cb
    );

    ABORT_APP_ON_FAILURE(
        node != nullptr,
        ESP_LOGE(TAG, "Failed to create Matter node")
    );

    for (std::size_t i = 0; i < LIGHT_COUNT; ++i) {
        endpoint_t *endpoint = create_light_endpoint(
            node,
            i,
            light_handles[i]
        );

        ABORT_APP_ON_FAILURE(
            endpoint != nullptr,
            ESP_LOGE(
                TAG,
                "Matter endpoint creation stopped at shelf %u",
                static_cast<unsigned>(i + 1)
            )
        );
    }

    app_sensors_create(node);
    esp_err_t err = esp_matter::start(app_event_cb);

    ABORT_APP_ON_FAILURE(
        err == ESP_OK,
        ESP_LOGE(
            TAG,
            "Failed to start Matter: %s",
            esp_err_to_name(err)
        )
    );


    for (const uint16_t endpoint_id : light_endpoint_ids) {
        ESP_ERROR_CHECK(
            app_driver_light_set_defaults(endpoint_id)
        );
    }

#if CONFIG_ENABLE_CHIP_SHELL
    esp_matter::console::diagnostics_register_commands();
    esp_matter::console::wifi_register_commands();
    esp_matter::console::factoryreset_register_commands();
    esp_matter::console::attribute_register_commands();
    esp_matter::console::init();
#endif

    ESP_LOGI(TAG, "Eight Matter dimmable-light endpoints are ready.");
    ESP_LOGI(TAG, "Wi-Fi credentials remain stored by Matter in NVS.");
    ESP_LOGI(TAG, "Fan: GPIO13 MCPWM; BMP280: SDA=GPIO21 SCL=GPIO19");
    ESP_LOGI(
        TAG,
        "GPIO map: 1=32 2=33 3=25 4=26 5=27 6=14 7=22 8=23"
    );
    ESP_LOGI(
        TAG,
        "BOOT: short press toggles all shelves; long press factory-resets Matter."
    );

    while (true) {
        app_sensors_report();
        vTaskDelay(pdMS_TO_TICKS(5000));
    }
}
