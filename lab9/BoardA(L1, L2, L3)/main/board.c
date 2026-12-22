// /* board.c - Board-specific hooks (BOARD A: green RGB LED) */

// /*
//  * SPDX-FileCopyrightText: 2017 Intel Corporation
//  * SPDX-FileContributor: 2018-2026 Espressif Systems (Shanghai) CO LTD
//  *
//  * SPDX-License-Identifier: Apache-2.0
//  */

// #include <stdio.h>
// #include "esp_log.h"
// #include "board.h"
// #include "led_strip.h"

// #define TAG "BOARD"

// // ---- Onboard RGB LED (WS2812) ----
// #define RGB_GPIO   38          // 38 on DevKitC-1 v1.1, 48 on v1.0
// #define RGB_RED    0           // Board A = green (Board B = blue: 0, 0, 40)
// #define RGB_GREEN  40
// #define RGB_BLUE   0

// static led_strip_handle_t rgb_strip = NULL;

// static void rgb_init(void)
// {
//     led_strip_config_t strip_cfg = {
//         .strip_gpio_num = RGB_GPIO,
//         .max_leds = 1,
//         .led_model = LED_MODEL_WS2812,
//     };
//     led_strip_rmt_config_t rmt_cfg = {
//         .resolution_hz = 10 * 1000 * 1000,
//     };
//     if (led_strip_new_rmt_device(&strip_cfg, &rmt_cfg, &rgb_strip) == ESP_OK) {
//         led_strip_clear(rgb_strip);
//     } else {
//         ESP_LOGE(TAG, "RGB LED init failed");
//     }
// }

// void board_rgb_set(uint8_t onoff)
// {
//     if (rgb_strip == NULL) {
//         return;
//     }
//     if (onoff) {
//         led_strip_set_pixel(rgb_strip, 0, RGB_RED, RGB_GREEN, RGB_BLUE);
//         led_strip_refresh(rgb_strip);
//     } else {
//         led_strip_clear(rgb_strip);
//     }
// }

// void board_init(void)
// {
//     rgb_init();
// }


/* main.c - Board A, Level 4: a Sensor Server that publishes its own chip
 * temperature every 10 s.
 *
 * Property 0x0054 = Present Device Operating Temperature (0.01 degC, int16).
 * On the air: 52 | MPID (low byte first) | value (low byte first),
 * for example 52 82 0A F1 0E  ->  0x0EF1 = 3825  ->  38.25 degC.
 *
 * Put this file in main/ of the project copied from
 * examples/bluetooth/esp_ble_mesh/sensor_models/sensor_server
 */

/*
 * SPDX-FileCopyrightText: 2017 Intel Corporation
 * SPDX-FileContributor: 2018-2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <stdio.h>
#include <string.h>
#include <math.h>
#include <inttypes.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "nvs_flash.h"
#include "driver/temperature_sensor.h"

#include "esp_ble_mesh_defs.h"
#include "esp_ble_mesh_common_api.h"
#include "esp_ble_mesh_networking_api.h"
#include "esp_ble_mesh_provisioning_api.h"
#include "esp_ble_mesh_config_model_api.h"
#include "esp_ble_mesh_sensor_model_api.h"

#include "ble_mesh_example_init.h"

#define TAG "SENSOR_A"

#define CID_ESP        0x02E5
#define PROP_DEV_TEMP  0x0054                       /* Present Device Operating Temperature */
#define PUBLISH_PERIOD_US  (10 * 1000000ULL)        /* one reading every 10 s */

static uint8_t dev_uuid[16] = { 0xdd, 0xdd };

static temperature_sensor_handle_t tsens;           /* the chip's own sensor */
static esp_timer_handle_t pub_timer;

static esp_ble_mesh_cfg_srv_t config_server = {
    .net_transmit = ESP_BLE_MESH_TRANSMIT(2, 20),
    .relay = ESP_BLE_MESH_RELAY_DISABLED,
    .relay_retransmit = ESP_BLE_MESH_TRANSMIT(2, 20),
    .beacon = ESP_BLE_MESH_BEACON_ENABLED,
#if defined(CONFIG_BLE_MESH_GATT_PROXY_SERVER)
    .gatt_proxy = ESP_BLE_MESH_GATT_PROXY_ENABLED,
#else
    .gatt_proxy = ESP_BLE_MESH_GATT_PROXY_NOT_SUPPORTED,
#endif
#if defined(CONFIG_BLE_MESH_FRIEND)
    .friend_state = ESP_BLE_MESH_FRIEND_ENABLED,
#else
    .friend_state = ESP_BLE_MESH_FRIEND_NOT_SUPPORTED,
#endif
    .default_ttl = 7,
};

/* The sensor state table: one sensor, property 0x0054, Format A, length 1
 * (format A stores length - 1, so 1 means a 2-byte value). */
NET_BUF_SIMPLE_DEFINE_STATIC(sensor_data_0, 2);

static esp_ble_mesh_sensor_state_t sensor_states[1] = {
    [0] = {
        .sensor_property_id = PROP_DEV_TEMP,
        .descriptor.positive_tolerance = ESP_BLE_MESH_SENSOR_UNSPECIFIED_POS_TOLERANCE,
        .descriptor.negative_tolerance = ESP_BLE_MESH_SENSOR_UNSPECIFIED_NEG_TOLERANCE,
        .descriptor.sampling_function = ESP_BLE_MESH_SAMPLING_UNSPECIFIED,
        .descriptor.measure_period = ESP_BLE_MESH_SENSOR_NOT_APPL_MEASURE_PERIOD,
        .descriptor.update_interval = ESP_BLE_MESH_SENSOR_NOT_APPL_UPDATE_INTERVAL,
        .sensor_data.format = ESP_BLE_MESH_SENSOR_DATA_FORMAT_A,
        .sensor_data.length = 1,
        .sensor_data.raw_value = &sensor_data_0,
    },
};

ESP_BLE_MESH_MODEL_PUB_DEFINE(sensor_pub, 20, ROLE_NODE);
static esp_ble_mesh_sensor_srv_t sensor_server = {
    .rsp_ctrl.get_auto_rsp = ESP_BLE_MESH_SERVER_RSP_BY_APP,
    .rsp_ctrl.set_auto_rsp = ESP_BLE_MESH_SERVER_RSP_BY_APP,
    .state_count = ARRAY_SIZE(sensor_states),
    .states = sensor_states,
};

ESP_BLE_MESH_MODEL_PUB_DEFINE(sensor_setup_pub, 20, ROLE_NODE);
static esp_ble_mesh_sensor_setup_srv_t sensor_setup_server = {
    .rsp_ctrl.get_auto_rsp = ESP_BLE_MESH_SERVER_RSP_BY_APP,
    .rsp_ctrl.set_auto_rsp = ESP_BLE_MESH_SERVER_RSP_BY_APP,
    .state_count = ARRAY_SIZE(sensor_states),
    .states = sensor_states,
};

static esp_ble_mesh_model_t root_models[] = {
    ESP_BLE_MESH_MODEL_CFG_SRV(&config_server),
    ESP_BLE_MESH_MODEL_SENSOR_SRV(&sensor_pub, &sensor_server),              /* root_models[1] */
    ESP_BLE_MESH_MODEL_SENSOR_SETUP_SRV(&sensor_setup_pub, &sensor_setup_server),
};

static esp_ble_mesh_elem_t elements[] = {
    ESP_BLE_MESH_ELEMENT(0, root_models, ESP_BLE_MESH_MODEL_NONE),
};

static esp_ble_mesh_comp_t composition = {
    .cid = CID_ESP,
    .element_count = ARRAY_SIZE(elements),
    .elements = elements,
};

static esp_ble_mesh_prov_t provision = {
    .uuid = dev_uuid,
    .output_size = 0,
    .output_actions = 0,
};

/* Read the chip temperature and build the 4-byte reading: MPID + value.
 * The ESP32-S3 is little-endian, so memcpy gives "low byte first". */
static void build_reading(uint8_t msg[4], float *celsius)
{
    float c = 0;
    temperature_sensor_get_celsius(tsens, &c);
    int16_t raw = (int16_t)lroundf(c * 100.0f);                 /* 0.01 degC: 38.25 -> 3825 */
    uint16_t mpid = ESP_BLE_MESH_SENSOR_DATA_FORMAT_A_MPID(1, PROP_DEV_TEMP);   /* 0x0A82 */
    memcpy(msg, &mpid, 2);                                      /* 82 0A */
    memcpy(msg + 2, &raw, 2);                                   /* e.g. F1 0E */
    *celsius = c;
}

/* esp_timer callback, every 10 s: publish a Sensor Status to the address the
 * phone set under "Publish" on the Sensor Server. Until that is set (or the
 * board is not provisioned) the call fails and only a warning is logged. */
static void publish_reading(void *arg)
{
    uint8_t msg[4];
    float c;

    build_reading(msg, &c);
    esp_err_t err = esp_ble_mesh_model_publish(&root_models[1],
                        ESP_BLE_MESH_MODEL_OP_SENSOR_STATUS, sizeof msg, msg, ROLE_NODE);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "publish: %s", esp_err_to_name(err));
    } else {
        ESP_LOGI(TAG, "published %.2f C: 52 %02X %02X %02X %02X",
                 c, msg[0], msg[1], msg[2], msg[3]);
    }
}

static void prov_complete(uint16_t net_idx, uint16_t addr, uint8_t flags, uint32_t iv_index)
{
    ESP_LOGI(TAG, "net_idx: 0x%04x, addr: 0x%04x", net_idx, addr);
    ESP_LOGI(TAG, "flags: 0x%02x, iv_index: 0x%08" PRIx32, flags, iv_index);
}

static void example_ble_mesh_provisioning_cb(esp_ble_mesh_prov_cb_event_t event,
                                             esp_ble_mesh_prov_cb_param_t *param)
{
    switch (event) {
    case ESP_BLE_MESH_PROV_REGISTER_COMP_EVT:
        ESP_LOGI(TAG, "ESP_BLE_MESH_PROV_REGISTER_COMP_EVT, err_code %d", param->prov_register_comp.err_code);
        break;
    case ESP_BLE_MESH_NODE_PROV_ENABLE_COMP_EVT:
        ESP_LOGI(TAG, "ESP_BLE_MESH_NODE_PROV_ENABLE_COMP_EVT, err_code %d", param->node_prov_enable_comp.err_code);
        break;
    case ESP_BLE_MESH_NODE_PROV_LINK_OPEN_EVT:
        ESP_LOGI(TAG, "ESP_BLE_MESH_NODE_PROV_LINK_OPEN_EVT, bearer %s",
            param->node_prov_link_open.bearer == ESP_BLE_MESH_PROV_ADV ? "PB-ADV" : "PB-GATT");
        break;
    case ESP_BLE_MESH_NODE_PROV_LINK_CLOSE_EVT:
        ESP_LOGI(TAG, "ESP_BLE_MESH_NODE_PROV_LINK_CLOSE_EVT, bearer %s",
            param->node_prov_link_close.bearer == ESP_BLE_MESH_PROV_ADV ? "PB-ADV" : "PB-GATT");
        break;
    case ESP_BLE_MESH_NODE_PROV_COMPLETE_EVT:
        ESP_LOGI(TAG, "ESP_BLE_MESH_NODE_PROV_COMPLETE_EVT");
        prov_complete(param->node_prov_complete.net_idx, param->node_prov_complete.addr,
            param->node_prov_complete.flags, param->node_prov_complete.iv_index);
        break;
    case ESP_BLE_MESH_NODE_PROV_RESET_EVT:
        ESP_LOGI(TAG, "ESP_BLE_MESH_NODE_PROV_RESET_EVT");
        break;
    default:
        break;
    }
}

static void example_ble_mesh_config_server_cb(esp_ble_mesh_cfg_server_cb_event_t event,
                                              esp_ble_mesh_cfg_server_cb_param_t *param)
{
    if (event == ESP_BLE_MESH_CFG_SERVER_STATE_CHANGE_EVT) {
        switch (param->ctx.recv_op) {
        case ESP_BLE_MESH_MODEL_OP_APP_KEY_ADD:
            ESP_LOGI(TAG, "ESP_BLE_MESH_MODEL_OP_APP_KEY_ADD");
            ESP_LOGI(TAG, "net_idx 0x%04x, app_idx 0x%04x",
                param->value.state_change.appkey_add.net_idx,
                param->value.state_change.appkey_add.app_idx);
            break;
        case ESP_BLE_MESH_MODEL_OP_MODEL_APP_BIND:
            ESP_LOGI(TAG, "ESP_BLE_MESH_MODEL_OP_MODEL_APP_BIND");
            ESP_LOGI(TAG, "elem_addr 0x%04x, app_idx 0x%04x, cid 0x%04x, mod_id 0x%04x",
                param->value.state_change.mod_app_bind.element_addr,
                param->value.state_change.mod_app_bind.app_idx,
                param->value.state_change.mod_app_bind.company_id,
                param->value.state_change.mod_app_bind.model_id);
            break;
        case ESP_BLE_MESH_MODEL_OP_MODEL_PUB_SET:
            ESP_LOGI(TAG, "ESP_BLE_MESH_MODEL_OP_MODEL_PUB_SET");
            break;
        default:
            break;
        }
    }
}

/* Keep the Get handler: a Sensor Get from the app is answered with the same
 * 4-byte reading that the timer publishes. */
static void example_ble_mesh_sensor_server_cb(esp_ble_mesh_sensor_server_cb_event_t event,
                                              esp_ble_mesh_sensor_server_cb_param_t *param)
{
    ESP_LOGI(TAG, "sensor event 0x%02x, opcode 0x%04" PRIx32 ", src 0x%04x, dst 0x%04x",
             event, param->ctx.recv_op, param->ctx.addr, param->ctx.recv_dst);

    if (event == ESP_BLE_MESH_SENSOR_SERVER_RECV_GET_MSG_EVT &&
        param->ctx.recv_op == ESP_BLE_MESH_MODEL_OP_SENSOR_GET) {
        uint8_t msg[4];
        float c;
        build_reading(msg, &c);
        esp_ble_mesh_server_model_send_msg(param->model, &param->ctx,
            ESP_BLE_MESH_MODEL_OP_SENSOR_STATUS, sizeof msg, msg);
    }
}

static esp_err_t ble_mesh_init(void)
{
    esp_err_t err;

    esp_ble_mesh_register_prov_callback(example_ble_mesh_provisioning_cb);
    esp_ble_mesh_register_config_server_callback(example_ble_mesh_config_server_cb);
    esp_ble_mesh_register_sensor_server_callback(example_ble_mesh_sensor_server_cb);

    err = esp_ble_mesh_init(&provision, &composition);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize mesh stack (err %d)", err);
        return err;
    }

    err = esp_ble_mesh_node_prov_enable((esp_ble_mesh_prov_bearer_t)(ESP_BLE_MESH_PROV_ADV | ESP_BLE_MESH_PROV_GATT));
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to enable mesh node (err %d)", err);
        return err;
    }

    ESP_LOGI(TAG, "BLE Mesh Sensor Node initialized");
    return err;
}

void app_main(void)
{
    esp_err_t err;

    ESP_LOGI(TAG, "Initializing...");

    err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    /* The chip's own temperature sensor (measures the die, not the room). */
    temperature_sensor_config_t cfg = TEMPERATURE_SENSOR_CONFIG_DEFAULT(10, 60);
    ESP_ERROR_CHECK(temperature_sensor_install(&cfg, &tsens));
    ESP_ERROR_CHECK(temperature_sensor_enable(tsens));

    err = bluetooth_init();
    if (err) {
        ESP_LOGE(TAG, "esp32_bluetooth_init failed (err %d)", err);
        return;
    }

    ble_mesh_get_dev_uuid(dev_uuid);

    err = ble_mesh_init();
    if (err) {
        ESP_LOGE(TAG, "Bluetooth mesh init failed (err %d)", err);
    }

    /* Start the 10 s timer at boot, so that readings also resume after a
     * power cycle (a provisioned board does not raise PROV_COMPLETE again). */
    const esp_timer_create_args_t targs = {
        .callback = publish_reading,
        .name = "pub_reading",
    };
    ESP_ERROR_CHECK(esp_timer_create(&targs, &pub_timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(pub_timer, PUBLISH_PERIOD_US));
}