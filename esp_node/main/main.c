// main.c (mesh_node)
// ESP32 BLE Mesh node with 4 dry contact inputs + 4 relay/LED outputs (independent control)

#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_err.h"

#include "esp_bt.h"
#include "esp_bt_main.h"
#include "nvs_flash.h"

#include "esp_ble_mesh_defs.h"
#include "esp_ble_mesh_common_api.h"
#include "esp_ble_mesh_networking_api.h"
#include "esp_ble_mesh_prov.h"
#include "esp_ble_mesh_generic_model_api.h"

#include "driver/gpio.h"

static const char *TAG = "mesh_node";

/* ==================== HW pin definitions ==================== */
static const int output_pins[4] = {2, 4, 16, 17};
static const int input_pins[4]  = {0, 5, 18, 19};

/* ==================== Mesh config ==================== */
static esp_ble_mesh_cfg_srv_t cfg_srv = {
    .relay = ESP_BLE_MESH_RELAY_ENABLED,
    .relay_retransmit = 0x01,
    .beacon = ESP_BLE_MESH_BEACON_DISABLED,
    .gatt_proxy = ESP_BLE_MESH_GATT_PROXY_ENABLED,
    .frnd = ESP_BLE_MESH_FRIEND_NOT_SUPPORTED,
    .default_ttl = 7,
};

/* Model states */
static uint8_t output_state[4] = {0};

/* Model server callback */
static void gen_onoff_server_cb(esp_ble_mesh_model_t *model,
                                esp_ble_mesh_msg_ctx_t *ctx,
                                esp_ble_mesh_server_recv_gen_onoff_set_t *set) {
    if (!ctx || !set) return;

    int element_idx = model->element->element_addr - elements[0].element_addr;
    int pin_idx = element_idx - 1; // karena element[0] untuk config
    if (pin_idx >= 0 && pin_idx < 4) {
        ESP_LOGI(TAG, "Element[%d] -> set output[%d]=%d", element_idx, pin_idx, set->onoff);
        gpio_set_level(output_pins[pin_idx], set->onoff);
        output_state[pin_idx] = set->onoff;
    }
}

/* Define 4 OnOff server models, masing-masing di element berbeda */
static esp_ble_mesh_model_t onoff_models[4] = {
    ESP_BLE_MESH_MODEL_GEN_ONOFF_SRV(NULL, NULL),
    ESP_BLE_MESH_MODEL_GEN_ONOFF_SRV(NULL, NULL),
    ESP_BLE_MESH_MODEL_GEN_ONOFF_SRV(NULL, NULL),
    ESP_BLE_MESH_MODEL_GEN_ONOFF_SRV(NULL, NULL),
};

/* Root element (cfg_srv + 4 OnOff server di element terpisah) */
static esp_ble_mesh_model_t root_models[] = {
    ESP_BLE_MESH_MODEL_CFG_SRV(&cfg_srv),
};

static esp_ble_mesh_elem_t elements[] = {
    ESP_BLE_MESH_ELEMENT(0, root_models, ESP_BLE_MESH_MODEL_NONE), // element 0 = config
    ESP_BLE_MESH_ELEMENT(0, &onoff_models[0], ESP_BLE_MESH_MODEL_NONE),
    ESP_BLE_MESH_ELEMENT(0, &onoff_models[1], ESP_BLE_MESH_MODEL_NONE),
    ESP_BLE_MESH_ELEMENT(0, &onoff_models[2], ESP_BLE_MESH_MODEL_NONE),
    ESP_BLE_MESH_ELEMENT(0, &onoff_models[3], ESP_BLE_MESH_MODEL_NONE),
};

static esp_ble_mesh_comp_t composition = {
    .cid = 0x02E5,
    .elements = elements,
    .element_count = ARRAY_SIZE(elements),
};

/* Provisioning config */
static esp_ble_mesh_prov_t provision = {
    .uuid = {0}, // akan diisi pakai MAC nanti
};

/* ==================== Input polling ==================== */
static void input_task(void *arg) {
    int last_state[4] = {1,1,1,1};

    for (int i = 0; i < 4; i++) {
        gpio_set_direction(input_pins[i], GPIO_MODE_INPUT);
        gpio_pullup_en(input_pins[i]);
    }

    while (1) {
        for (int i = 0; i < 4; i++) {
            int level = gpio_get_level(input_pins[i]);
            if (level != last_state[i]) {
                last_state[i] = level;
                uint8_t onoff = (level == 0) ? 1 : 0;
                ESP_LOGI(TAG, "Input[%d] changed -> publish=%d", i, onoff);

                esp_ble_mesh_model_t *model = &onoff_models[i];
                if (model && model->pub && model->pub->addr != 0) {
                    esp_ble_mesh_model_publish(model,
                        ESP_BLE_MESH_MODEL_OP_GEN_ONOFF_STATUS,
                        1, &onoff, 0, false, NULL);
                }
            }
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

/* Provisioning callback */
static void prov_cb(esp_ble_mesh_prov_cb_event_t event,
                    esp_ble_mesh_prov_cb_param_t *param) {
    switch (event) {
    case ESP_BLE_MESH_PROV_REGISTER_COMP_EVT:
        ESP_LOGI(TAG, "Provision register comp event");
        break;
    case ESP_BLE_MESH_PROV_COMPLETE_EVT:
        ESP_LOGI(TAG, "Provision complete");
        break;
    default:
        break;
    }
}

/* ==================== Main ==================== */
void app_main(void) {
    ESP_LOGI(TAG, "Starting mesh_node 4in4out independent");

    nvs_flash_init();
    esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    esp_bt_controller_init(&bt_cfg);
    esp_bt_controller_enable(ESP_BT_MODE_BLE);
    esp_bluedroid_init();
    esp_bluedroid_enable();

    // isi UUID pakai MAC supaya unik
    uint8_t mac[6];
    esp_read_mac(mac, ESP_MAC_BT);
    memcpy(provision.uuid, mac, 6);

    esp_ble_mesh_register_prov_callback(prov_cb);
    esp_ble_mesh_register_generic_server_callback(gen_onoff_server_cb);
    esp_ble_mesh_init(&provision, &composition);
    esp_ble_mesh_node_prov_enable(ESP_BLE_MESH_PROV_ADV | ESP_BLE_MESH_PROV_GATT);

    for (int i = 0; i < 4; i++) {
        gpio_reset_pin(output_pins[i]);
        gpio_set_direction(output_pins[i], GPIO_MODE_OUTPUT);
        gpio_set_level(output_pins[i], 0);
    }

    xTaskCreate(input_task, "input_task", 4096, NULL, 5, NULL);

    ESP_LOGI(TAG, "mesh_node initialized");
}
