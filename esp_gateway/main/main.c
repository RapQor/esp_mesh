// main.c (mesh_gateway) - maximal/practical template
// Build with ESP-IDF (enable esp_ble_mesh, esp-mqtt, WiFi)
#include <stdio.h>
#include <string.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_err.h"
#include "nvs_flash.h"
#include "esp_event.h"
#include "esp_system.h"

#include "esp_netif.h"
#include "esp_wifi.h"
#include "esp_eth.h"

#include "mqtt_client.h"

#include "esp_bt.h"
#include "esp_bt_main.h"
#include "esp_ble_mesh_defs.h"
#include "esp_ble_mesh_common_api.h"
#include "esp_ble_mesh_networking_api.h"
#include "esp_ble_mesh_prov.h"
#include "esp_ble_mesh_config_model_api.h"
#include "esp_ble_mesh_generic_model_api.h"

static const char *TAG = "mesh_gateway";

/* ====== CONFIG ====== */
#define WIFI_SSID    "YOUR_WIFI_SSID"
#define WIFI_PASS    "YOUR_WIFI_PASS"
#define MQTT_URI     "mqtt://broker.hivemq.com"

#define APP_IDX_DEFAULT 0x0000   // replace with proper app_idx after provisioning and app key bind
#define NET_IDX_DEFAULT 0x0000   // replace with proper net_idx after provisioning

/* ====== GLOBALS ====== */
static esp_mqtt_client_handle_t mqtt_client = NULL;
static bool wifi_connected = false;
static bool mqtt_connected = false;

/* ====== Mesh provisioning config (gateway acts as provisioner) ======
   Provision.uuid should be unique for this gateway. We fill with MAC at runtime.
*/
static esp_ble_mesh_prov_t provision = {
    .uuid = {0}, /* set at runtime using BT MAC */
    .oob_info = 0x0000,
    .output_size = 0,
    .output_actions = 0,
};

/* ====== Mesh composition: one element with Generic OnOff Client ====== */
static void generic_client_cb(esp_ble_mesh_generic_client_cb_event_t event,
                              esp_ble_mesh_generic_client_cb_param_t *param);

static esp_ble_mesh_model_t root_models[] = {
    ESP_BLE_MESH_MODEL_CFG_SRV(NULL),
    ESP_BLE_MESH_MODEL_GEN_ONOFF_CLI(generic_client_cb),
};

static esp_ble_mesh_elem_t elements[] = {
    ESP_BLE_MESH_ELEMENT(0, root_models, ESP_BLE_MESH_MODEL_NONE),
};

static esp_ble_mesh_comp_t composition = {
    .cid = 0x02E5,
    .elements = elements,
    .element_count = ARRAY_SIZE(elements),
};

static esp_ble_mesh_cfg_srv_t cfg_srv = {
    .relay = ESP_BLE_MESH_RELAY_ENABLED,
    .beacon = ESP_BLE_MESH_BEACON_DISABLED,
    .gatt_proxy = ESP_BLE_MESH_GATT_PROXY_ENABLED,
    .frnd = ESP_BLE_MESH_FRIEND_NOT_SUPPORTED,
    .default_ttl = 7,
};

/* ====== Helper: WiFi init (simple blocking connect) ====== */
static void wifi_event_handler(void* arg, esp_event_base_t event_base,
                               int32_t event_id, void* event_data) {
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        ESP_LOGW(TAG, "WiFi disconnected, reconnecting...");
        wifi_connected = false;
        esp_wifi_connect();
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t* event = (ip_event_got_ip_t*) event_data;
        ESP_LOGI(TAG, "Got IP:" IPSTR, IP2STR(&event->ip_info.ip));
        wifi_connected = true;
    }
}

static void wifi_init_sta(void)
{
    esp_netif_init();
    esp_event_loop_create_default();
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    esp_wifi_init(&cfg);
    esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL);
    esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL);

    wifi_config_t wifi_config = {
        .sta = {
            .ssid = WIFI_SSID,
            .password = WIFI_PASS,
            .threshold.authmode = WIFI_AUTH_WPA2_PSK,
        },
    };
    esp_wifi_set_mode(WIFI_MODE_STA);
    esp_wifi_set_config(WIFI_IF_STA, &wifi_config);
    esp_wifi_start();

    ESP_LOGI(TAG, "Connecting to WiFi SSID:%s ...", WIFI_SSID);
    // Blocking wait (simple)
    while (!wifi_connected) {
        vTaskDelay(pdMS_TO_TICKS(200));
    }
    ESP_LOGI(TAG, "WiFi connected");
}

/* ====== MQTT handlers ====== */
static esp_err_t mqtt_event_handler_cb(esp_mqtt_event_handle_t event)
{
    switch (event->event_id) {
    case MQTT_EVENT_CONNECTED:
        ESP_LOGI(TAG, "MQTT connected");
        mqtt_connected = true;
        // Subscribe to command topic wildcard
        esp_mqtt_client_subscribe(mqtt_client, "mesh/cmd/#", 0);
        break;
    case MQTT_EVENT_DISCONNECTED:
        ESP_LOGW(TAG, "MQTT disconnected");
        mqtt_connected = false;
        break;
    case MQTT_EVENT_DATA:
        ESP_LOGI(TAG, "MQTT topic=%.*s data=%.*s",
                 event->topic_len, event->topic,
                 event->data_len, event->data);
        // Topic expected: mesh/cmd/<addr_hex>/<element_idx>
        {
            char topic[64] = {0};
            memcpy(topic, event->topic, event->topic_len);
            char *saveptr = NULL;
            char *tok = strtok_r(topic, "/", &saveptr); // "mesh"
            tok = strtok_r(NULL, "/", &saveptr); // "cmd"
            tok = strtok_r(NULL, "/", &saveptr); // "<addr_hex>"
            if (tok) {
                uint16_t addr = (uint16_t)strtol(tok, NULL, 0); // allow 0x0001 or decimal
                char *elem_tok = strtok_r(NULL, "/", &saveptr); // "<element_idx>"
                int elem_idx = 0;
                if (elem_tok) elem_idx = atoi(elem_tok);
                // payload: "ON" or "OFF"
                if (event->data_len > 0) {
                    if (strncasecmp(event->data, "ON", 2) == 0) {
                        // send onoff set = 1 to addr's element (elem_idx)
                        ESP_LOGI(TAG, "MQTT->Mesh: set addr 0x%04x element %d -> ON", addr, elem_idx);
                        // call helper send
                        // note: ensure app_idx/net_idx are correctly set (APP_IDX_DEFAULT), provision must have created appkey binding
                        extern esp_ble_mesh_model_t root_models[]; // client model is in root_models[1]
                        esp_ble_mesh_model_t *client = &root_models[1]; // index 1 is our OnOff Client
                        // craft message: set model's publish address temporarily and publish
                        if (client && client->pub) {
                            client->pub->addr = addr; // set unicast destination address
                            uint8_t value = 1;
                            esp_err_t ret = esp_ble_mesh_model_publish(client,
                                ESP_BLE_MESH_MODEL_OP_GEN_ONOFF_SET,
                                sizeof(value), &value, 0, false, NULL);
                            if (ret != ESP_OK) ESP_LOGW(TAG, "publish failed: %d", ret);
                        } else {
                            ESP_LOGW(TAG, "Client model or pub not configured");
                        }
                    } else if (strncasecmp(event->data, "OFF", 3) == 0) {
                        ESP_LOGI(TAG, "MQTT->Mesh: set addr 0x%04x element %d -> OFF", addr, elem_idx);
                        extern esp_ble_mesh_model_t root_models[];
                        esp_ble_mesh_model_t *client = &root_models[1];
                        if (client && client->pub) {
                            client->pub->addr = addr;
                            uint8_t value = 0;
                            esp_err_t ret = esp_ble_mesh_model_publish(client,
                                ESP_BLE_MESH_MODEL_OP_GEN_ONOFF_SET,
                                sizeof(value), &value, 0, false, NULL);
                            if (ret != ESP_OK) ESP_LOGW(TAG, "publish failed: %d", ret);
                        }
                    }
                }
            }
        }
        break;
    default:
        break;
    }
    return ESP_OK;
}

static void mqtt_app_start(void)
{
    esp_mqtt_client_config_t cfg = {
        .uri = MQTT_URI,
    };
    mqtt_client = esp_mqtt_client_init(&cfg);
    esp_mqtt_client_register_event(mqtt_client, ESP_EVENT_ANY_ID, mqtt_event_handler_cb, NULL);
    esp_mqtt_client_start(mqtt_client);
}

/* ====== Mesh Provisioner callbacks ====== */
static void prov_cb(esp_ble_mesh_prov_cb_event_t event,
                    esp_ble_mesh_prov_cb_param_t *param)
{
    switch (event) {
    case ESP_BLE_MESH_PROV_REGISTER_COMP_EVT:
        ESP_LOGI(TAG, "Provisioner: register comp");
        break;
    case ESP_BLE_MESH_NODE_PROV_COMPLETE_EVT:
        ESP_LOGI(TAG, "Provisioner: node provision complete");
        // here you may bind appkey, set publication & subscription for the new node programmatically
        break;
    default:
        break;
    }
}

/* ====== Generic Client callback: receive statuses from nodes ====== */
static void generic_client_cb(esp_ble_mesh_generic_client_cb_event_t event,
                              esp_ble_mesh_generic_client_cb_param_t *param)
{
    if (event == ESP_BLE_MESH_GENERIC_CLIENT_GET_STATE_EVT ||
        event == ESP_BLE_MESH_GENERIC_CLIENT_SET_STATE_EVT) {
        if (param->ctx.recv_op == ESP_BLE_MESH_MODEL_OP_GEN_ONOFF_STATUS) {
            uint16_t src = param->ctx.addr;
            uint8_t present = param->value.onoff.cur;
            ESP_LOGI(TAG, "Received OnOff Status from 0x%04x = %d", src, present);
            // Publish to MQTT: mesh/status/<src>
            if (mqtt_connected && mqtt_client) {
                char topic[64];
                char payload[16];
                snprintf(topic, sizeof(topic), "mesh/status/0x%04x", src);
                snprintf(payload, sizeof(payload), "%d", present);
                esp_mqtt_client_publish(mqtt_client, topic, payload, 0, 1, 0);
            }
        }
    }
}

/* ====== Initialize Bluetooth Mesh (Provisioner + client model) ====== */
static void mesh_init(void)
{
    esp_err_t err;

    // NVS done outside (app_main)
    esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    esp_bt_controller_init(&bt_cfg);
    esp_bt_controller_enable(ESP_BT_MODE_BLE);
    esp_bluedroid_init();
    esp_bluedroid_enable();

    // set unique UUID for this gateway using BT MAC
    uint8_t mac[6];
    esp_read_mac(mac, ESP_MAC_BT);
    memcpy(provision.uuid, mac, 6);

    esp_ble_mesh_register_prov_callback(prov_cb);
    esp_ble_mesh_register_generic_client_callback(generic_client_cb);

    // init mesh stack (cfg server + composition)
    err = esp_ble_mesh_init(&cfg_srv, &composition);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Mesh init failed: %d", err);
        return;
    }

    // enable provisioner mode: accept unprovisioned devices
    esp_ble_mesh_provisioner_prov_enable(); // function available in newer IDF variants
    ESP_LOGI(TAG, "Mesh provisioner initialized");
}

/* ====== app_main ====== */
void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_flash_init();
    }

    ESP_LOGI(TAG, "Starting mesh_gateway");

    // WiFi connect
    wifi_init_sta();

    // Start MQTT after WiFi connected
    mqtt_app_start();

    // Initialize mesh (provisioner + client model)
    mesh_init();

    // main loop - keep alive
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
