/**
 * @file blesh.c
 * @brief ESP32 BLE Remotesensig Controller using ESP-IDF Bluedroid Stack.
 *
 * @overview
 * Operates as a hybrid BLE Beacon + GATT Server:
 *  1. Broadcasts live Fire/Gas sensor status and Lighting state inside 4-byte
 *     Manufacturer-Specific Data (connectionless, readable by any scanner).
 *  2. Exposes a connectable GATT Lighting Service allowing a smartphone app
 *     to read or toggle the onboard/relay light via GPIO.
 */


#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_system.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "driver/gpio.h"
/* ESP-IDF Bluedroid Bluetooth Stack Headers */
#include "esp_bt.h"
#include "esp_gap_ble_api.h"
#include "esp_gatts_api.h"
#include "esp_bt_defs.h"
#include "esp_bt_main.h"
#include "esp_gatt_common_api.h"
/* Logging & Hardware Configuration */
#define TAG "ESP32_Remotesensing"
#define LIGHT_GPIO GPIO_NUM_2

/* BLE Application & GAP Profile Identifiers */
#define PROFILE_APP_ID          0
#define DEVICE_NAME             "ESP32_Remotesensing"



/* Runtime Device States & Attribute Handles */
static uint8_t  fire_status = 0;                    // 0 = Normal/Safe, 1 = Fire/Gas Alert
static uint8_t  light_state = 0;                    // 0 = Light OFF,   1 = Light ON


/**
 * 4-Byte Manufacturer-Specific Advertising Payload:
 *  - Byte 0: Company ID LSB (0xFF = Test/Development ID)
 *  - Byte 1: Company ID MSB (0xFF = Test/Development ID)
 *  - Byte 2: Live Fire/Gas Alert Status (0x00 or 0x01)
 *  - Byte 3: Live Lighting Indicator State (0x00 or 0x01)
 */
static uint8_t mfg_payload[4] = {0xFF, 0xFF, 0x00, 0x00};


static uint8_t adv_config_done = 0;
#define adv_config_flag      (1 << 0)
#define scan_rsp_config_flag (1 << 1)

/**
 * Legacy BLE Advertising Payload Configuration (31-byte strict maximum):
 *  - Flags (3B) + Complete Name "ESP32_Remotesensing" (17B) + Mfg Data (6B) = 26 Bytes total
 */
static esp_ble_adv_data_t adv_data = {
    
    .set_scan_rsp = false,
    .include_name = false,
    .include_txpower = false,
    .min_interval = 0x0006, //slave connection min interval, Time = min_interval * 1.25 msec
    .max_interval = 0x0010, //slave connection max interval, Time = max_interval * 1.25 msec
    .appearance = 0x00,
    .manufacturer_len = sizeof(mfg_payload),
    .p_manufacturer_data = mfg_payload,
    .service_data_len = 0,
    .p_service_data = NULL,
    .service_uuid_len = 0,
    .p_service_uuid = NULL,
    .flag = (ESP_BLE_ADV_FLAG_GEN_DISC | ESP_BLE_ADV_FLAG_BREDR_NOT_SPT),
};

/**
 * GAP Advertising Parameters:
 *  - Interval tuned between 500 ms and 2,000 ms (in 0.625 ms BLE ticks) to balance
 *    low power consumption with acceptable fire-alert latency.
 *  - ADV_TYPE_IND enables both passive beacon scanning and active GATT connections.
 */
static esp_ble_adv_params_t adv_params = {
    .adv_int_min        = 0x0320, // 800 * 0.625 ms = 500 ms
    .adv_int_max        = 0x0C80, // 3200 * 0.625 ms = 2,000 ms
    .adv_type           = ADV_TYPE_IND, // Allows unconnected scanning AND connecting to write commands
    .own_addr_type      = BLE_ADDR_TYPE_RPA_PUBLIC,//BLE_ADDR_TYPE_PUBLIC,
    .channel_map        = ADV_CHNL_ALL,
    .adv_filter_policy  = ADV_FILTER_ALLOW_SCAN_ANY_CON_ANY,
};

// scan response data
static esp_ble_adv_data_t scan_rsp_data = {
    .set_scan_rsp = true,
    .include_name = true,
    .include_txpower = true,
    .appearance = 0x00,
    .manufacturer_len = 0, //TEST_MANUFACTURER_DATA_LEN,
    .p_manufacturer_data =  NULL, //&test_manufacturer[0],
    .service_data_len = 0,
    .p_service_data = NULL,
    //.service_uuid_len = sizeof(adv_service_uuid128),
    //.p_service_uuid = adv_service_uuid128,
    .flag = (ESP_BLE_ADV_FLAG_GEN_DISC | ESP_BLE_ADV_FLAG_BREDR_NOT_SPT),
};

/**
 * Sitting a modular configuation for profiles number, and their IDs 
 * 
 */
#define PROFILE_NUM                     1
#define PROFILE_A_APP_ID                0
#define PROFILE_A_SVC_NUM               1
#define PROFILE_A_LIGHT_SVC_NUM         0
#define PROFILE_A_SERVICE_UUID_LIGHT    0x00FF
#define PROFILE_A_CHAR_UUID_TEST_A      0xFF01
#define PROFILE_A_DESCR_UUID_TEST_A     0x2902
#define PROFILE_A_NUM_HANDLE_TEST_A     4
/************************* 
 * A GATT profile can contain one or more services 
 * Each service may contain one or more Characteristics
 * Each Characteristic contain Descriptor
 * 
 ***********************/
 /**
  * GATT profile service instant
  */
 typedef struct{
    esp_gatt_srvc_id_t service_id;
    esp_bt_uuid_t char_uuid;
    esp_bt_uuid_t descr_uuid;
    esp_gatt_char_prop_t property;
    esp_gatt_perm_t perm;
    uint16_t service_handle;
    uint16_t char_handle;
    uint16_t descr_handle;
 }gatt_service_inst;



/**
 * GATT profile instant
 */
struct gatts_profile_inst {
    gatt_service_inst svcs[PROFILE_A_SVC_NUM]; //Services num included in one pofile
    esp_gatts_cb_t gatts_cb;// GATT event handler(callback) 
    uint16_t gatts_if;//GATT interface  linked later to a profile as a mark
    uint16_t app_id;//Application/profile index number defined in gatt layer
    uint16_t conn_id; //assigned when connecting to a client,
};


/**
 * Declaration for gatt_profileA handler
 */
static void gatts_profileA_event_handler(esp_gatts_cb_event_t event, esp_gatt_if_t gatts_if, esp_ble_gatts_cb_param_t *param) ;


/**
 * An array of profiles allocated in gatt layer
 * Any pofile and its properties can be allocated in gl_profile_tab
 */
static struct gatts_profile_inst gl_profile_tab[PROFILE_NUM] = {
    
   [PROFILE_A_APP_ID]={.gatts_cb=gatts_profileA_event_handler,.gatts_if=ESP_GATT_IF_NONE,
                      .svcs[PROFILE_A_LIGHT_SVC_NUM].service_id.id.uuid.uuid.uuid16=PROFILE_A_SERVICE_UUID_LIGHT,
                      .svcs[PROFILE_A_LIGHT_SVC_NUM].service_id.id.uuid.len=ESP_UUID_LEN_16,
                      .svcs[PROFILE_A_LIGHT_SVC_NUM].service_id.id.inst_id=0x00,
                      .svcs[PROFILE_A_LIGHT_SVC_NUM].service_id.is_primary=true,
                      .svcs[PROFILE_A_LIGHT_SVC_NUM].char_uuid.uuid.uuid16=PROFILE_A_CHAR_UUID_TEST_A,
                      .svcs[PROFILE_A_LIGHT_SVC_NUM].char_uuid.len=ESP_UUID_LEN_16,
                      .svcs[PROFILE_A_LIGHT_SVC_NUM].property=ESP_GATT_CHAR_PROP_BIT_READ | ESP_GATT_CHAR_PROP_BIT_WRITE | ESP_GATT_CHAR_PROP_BIT_NOTIFY,
                      .svcs[PROFILE_A_LIGHT_SVC_NUM].perm= ESP_GATT_PERM_READ | ESP_GATT_PERM_WRITE,
                      .svcs[PROFILE_A_LIGHT_SVC_NUM].descr_uuid.uuid.uuid16=PROFILE_A_DESCR_UUID_TEST_A,
                      .svcs[PROFILE_A_LIGHT_SVC_NUM].descr_uuid.len=ESP_UUID_LEN_16,},
};


/**
 * @brief Syncs current sensor and light states into the BLE advertising packet.
 *
 * Updates the manufacturer payload bytes and pushes the new buffer to the BLE controller.
 * Completion triggers ESP_GAP_BLE_ADV_DATA_SET_COMPLETE_EVT to start/refresh broadcasting.
 */
static void update_advertising_status(void) {
    esp_ble_gap_stop_advertising();
    fire_status =fire_status+100;
    mfg_payload[2] = fire_status;
    mfg_payload[3] = light_state;
    // Re-configuring adv_data triggers ESP_GAP_BLE_ADV_DATA_SET_COMPLETE_EVT, restarting advertising
    esp_ble_gap_config_adv_data(&adv_data);
}

/**
 * @brief GAP (Generic Access Profile) Event Callback.
 *
 * Manages advertising lifecycle transitions after payload configuration or start commands.
 * It also manages connecting and disconnecting operations.
 * @param event GAP callback event type
 * @param param Union containing event-specific status and parameters
 */
static void gap_event_handler(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param)
{
    ESP_LOGI(TAG, "gap_handler_called");
    switch(event)
    {
         /*once the Bluetooth stack finishes enabling or disabling local privacy (Resolvable Private Address / RPA generation) 
         after you call esp_ble_gap_config_local_privacy(true)*/
        case ESP_GAP_BLE_SET_LOCAL_PRIVACY_COMPLETE_EVT:
            if (param->local_privacy_cmpl.status != ESP_BT_STATUS_SUCCESS) 
            {
                ESP_LOGE(TAG, "Local privacy config failed: 0x%x", param->local_privacy_cmpl.status);
            } 
            else 
            {
                ESP_LOGI(TAG, "Local privacy (RPA) enabled!");
                // Move your adv_data configuration right here!
                esp_err_t ret = esp_ble_gap_config_adv_data(&adv_data);
                if (ret != ESP_OK) 
                {
                    ESP_LOGE(TAG, "Config adv data failed: 0x%x", ret);
                }
            }
            adv_config_done |= adv_config_flag;
            //config scan response data
            esp_err_t ret = esp_ble_gap_config_adv_data(&scan_rsp_data);
            if (ret)
            {
            ESP_LOGE(TAG, "config scan response data failed, error code = %x", ret);
            }
            adv_config_done |= scan_rsp_config_flag;
        break;

        /* Once advertising data was set, this event is emitted and then advertising starts  in accordance with advertising parameters */
        case ESP_GAP_BLE_ADV_DATA_SET_COMPLETE_EVT:
            adv_config_done &= (~adv_config_flag); /* scan response and advertising data are both transmitted, so if one of them is out, omit the other */
            if (adv_config_done == 0)
            {
                esp_ble_gap_start_advertising(&adv_params);
                ESP_LOGE(TAG, "gap: started advertising");
            }
        break;
        /* Same as  avertising, */
        case ESP_GAP_BLE_SCAN_RSP_DATA_SET_COMPLETE_EVT:
             adv_config_done &= (~scan_rsp_config_flag);
            if (adv_config_done == 0)
            {
                esp_ble_gap_start_advertising(&adv_params);
                ESP_LOGE(TAG, "gap: started scanning");
            }
        break;
            /*advertising start complete event to indicate advertising start successfully or failed*/
        case ESP_GAP_BLE_ADV_START_COMPLETE_EVT:
            if (param->adv_start_cmpl.status != ESP_BT_STATUS_SUCCESS) 
            {
                ESP_LOGE(TAG, "Advertising start failed, status %d", param->adv_start_cmpl.status);
                break;
            }
            ESP_LOGI(TAG, "Advertising start successfully");
        break;
        /*whenever the ESP32's Bluetooth controller finishes stopping active advertising—either 
          because your code explicitly called esp_ble_gap_stop_advertising() or 
          because a timeout/directed-advertising cycle ended.*/
        case ESP_GAP_BLE_ADV_STOP_COMPLETE_EVT:
            if (param->adv_start_cmpl.status != ESP_BT_STATUS_SUCCESS)
            {
                ESP_LOGE(TAG, "Advertising stop failed, status %d", param->adv_stop_cmpl.status);
                break;
            }
            ESP_LOGI(TAG, "Advertising stop successfully");
        break;
        /* whenever the active BLE connection's timing parameters change */
        case ESP_GAP_BLE_UPDATE_CONN_PARAMS_EVT:
         ESP_LOGI(TAG, "Connection params update, status %d, conn_int %d, latency %d, timeout %d",
                  param->update_conn_params.status,
                  param->update_conn_params.conn_int,
                  param->update_conn_params.latency,
                  param->update_conn_params.timeout);
        break;
        // 3. Phone initiates pairing -> Accept the security request
        case ESP_GAP_BLE_SEC_REQ_EVT:
            ESP_LOGI(TAG, "requesting_pairing");
            esp_ble_gap_security_rsp(param->ble_security.ble_req.bd_addr, true);
        break;

        // 4. Display 6-digit passkey in logs (if iocap == ESP_IO_CAP_OUT)
        case ESP_GAP_BLE_PASSKEY_NOTIF_EVT:
            ESP_LOGW(TAG, ">>> PAIRING PASSKEY: %06lu <<<", (unsigned long)param->ble_security.key_notif.passkey);
        break;

        // 5. Log pairing & bonding result
        case ESP_GAP_BLE_AUTH_CMPL_EVT:
            if (param->ble_security.auth_cmpl.success) {
                ESP_LOGI(TAG, "Pairing & Bonding SUCCESS!");
            } else {
                ESP_LOGE(TAG, "Pairing FAILED, reason: 0x%x", param->ble_security.auth_cmpl.fail_reason);
            }
        break;

        default:
        break;
        
        
    }
}

/**
 * @brief GATTS (GATT Server) Event Callback.
 *
 * Handles service registration, characteristic creation, and client Read/Write/Disconnect
 * operations for remote lighting control.
 *
 * @param event    GATT server event type
 * @param gatts_if GATT server interface identifier
 * @param param    Event parameters (handles, connection IDs, write payloads)
 */
static void gatts_profileA_event_handler(esp_gatts_cb_event_t event, esp_gatt_if_t gatts_if, esp_ble_gatts_cb_param_t *param) {
    ESP_LOGI(TAG, "gatt_handler_called");
    switch (event) {
        case ESP_GATTS_REG_EVT: {
            esp_ble_gap_set_device_name(DEVICE_NAME);
            esp_ble_gap_config_local_privacy(true); // Enable RPA generation
            esp_gatt_srvc_id_t light_srvc_id = {
                .is_primary =           gl_profile_tab[PROFILE_A_APP_ID].svcs[PROFILE_A_LIGHT_SVC_NUM].property,
                .id.inst_id =           gl_profile_tab[PROFILE_A_APP_ID].svcs[PROFILE_A_LIGHT_SVC_NUM].service_id.id.inst_id,
                .id.uuid.len =          gl_profile_tab[PROFILE_A_APP_ID].svcs[PROFILE_A_LIGHT_SVC_NUM].service_id.id.uuid.len,
                .id.uuid.uuid.uuid16 =  gl_profile_tab[PROFILE_A_APP_ID].svcs[PROFILE_A_LIGHT_SVC_NUM].service_id.id.uuid.uuid.uuid16,
            };
            esp_ble_gatts_create_service(gatts_if, &light_srvc_id, PROFILE_A_NUM_HANDLE_TEST_A);
            break;
        }

        case ESP_GATTS_CREATE_EVT: {

            gl_profile_tab[PROFILE_A_APP_ID].svcs[PROFILE_A_LIGHT_SVC_NUM].service_handle = param->create.service_handle;
            esp_ble_gatts_start_service(gl_profile_tab[PROFILE_A_APP_ID].svcs[PROFILE_A_LIGHT_SVC_NUM].service_handle);

            esp_bt_uuid_t light_uuid = { .len = gl_profile_tab[PROFILE_A_APP_ID].svcs[PROFILE_A_LIGHT_SVC_NUM].char_uuid.len,
                 .uuid.uuid16 = gl_profile_tab[PROFILE_A_APP_ID].svcs[PROFILE_A_LIGHT_SVC_NUM].char_uuid.uuid.uuid16 };
            esp_ble_gatts_add_char(gl_profile_tab[PROFILE_A_APP_ID].svcs[PROFILE_A_LIGHT_SVC_NUM].service_handle, &light_uuid,
                                   gl_profile_tab[PROFILE_A_APP_ID].svcs[PROFILE_A_LIGHT_SVC_NUM].perm,
                                   gl_profile_tab[PROFILE_A_APP_ID].svcs[PROFILE_A_LIGHT_SVC_NUM].property,
                                   NULL, NULL);
            break;
        }

        case ESP_GATTS_ADD_CHAR_EVT:
            uint16_t length = 0;
            const uint8_t *prf_char;
            gl_profile_tab[PROFILE_A_APP_ID].svcs[PROFILE_A_LIGHT_SVC_NUM].char_handle = param->add_char.attr_handle; 
            esp_err_t get_attr_ret = esp_ble_gatts_get_attr_value(param->add_char.attr_handle,  &length, &prf_char);
            if (get_attr_ret == ESP_FAIL){
                ESP_LOGE(TAG, "ILLEGAL HANDLE");
            }
            ESP_LOGI(TAG, "the gatts demo char length = %x", length);
            esp_err_t add_descr_ret = esp_ble_gatts_add_char_descr(gl_profile_tab[PROFILE_A_APP_ID].svcs[PROFILE_A_LIGHT_SVC_NUM].service_handle,
                                                                 &gl_profile_tab[PROFILE_A_APP_ID].svcs[PROFILE_A_LIGHT_SVC_NUM].descr_uuid,
                                                                gl_profile_tab[PROFILE_A_APP_ID].svcs[PROFILE_A_LIGHT_SVC_NUM].perm, NULL, NULL);
        if (add_descr_ret){
            ESP_LOGE(TAG, "add char descr failed, error code =%x", add_descr_ret);
        }
        break;
         case ESP_GATTS_ADD_CHAR_DESCR_EVT:
        gl_profile_tab[PROFILE_A_APP_ID].svcs[PROFILE_A_LIGHT_SVC_NUM].descr_handle = param->add_char_descr.attr_handle;
        ESP_LOGI(TAG, "Descriptor add, status %d, attr_handle %d, service_handle %d",
                 param->add_char_descr.status, param->add_char_descr.attr_handle, param->add_char_descr.service_handle);
        break;

        case ESP_GATTS_READ_EVT: {
            esp_gatt_rsp_t rsp;
            memset(&rsp, 0, sizeof(esp_gatt_rsp_t));
            rsp.attr_value.handle = param->read.handle;
            rsp.attr_value.len = 1;
            rsp.attr_value.value[0] = light_state;
            esp_ble_gatts_send_response(gatts_if, param->read.conn_id, param->read.trans_id, ESP_GATT_OK, &rsp);
            break;
        }

        case ESP_GATTS_WRITE_EVT: {
            if (param->write.handle == gl_profile_tab[PROFILE_A_APP_ID].svcs[PROFILE_A_LIGHT_SVC_NUM].char_handle && param->write.len == 1) {
                ESP_LOGI(TAG, "CMRECeived %d", (uint8_t)param->write.value[0]);
                light_state = param->write.value[0] ? (uint8_t)1 : 0;
                gpio_set_level(LIGHT_GPIO, light_state);
                ESP_LOGI(TAG, "Command received: Light %s", light_state ? "ON" : "OFF");
                // Update the advertised broadcast data with the new light indicator
                update_advertising_status();
            }
            if (param->write.need_rsp) {
                esp_ble_gatts_send_response(gatts_if, param->write.conn_id, param->write.trans_id, ESP_GATT_OK, NULL);
            }
            break;
        }

        case ESP_GATTS_DISCONNECT_EVT:
            ESP_LOGI(TAG, "Phone disconnected, resuming advertising...");
            esp_ble_gap_start_advertising(&adv_params);
            break;

        default:
            break;
    }
}

static void gatts_event_handler(esp_gatts_cb_event_t event, esp_gatt_if_t gatts_if, esp_ble_gatts_cb_param_t *param)
{
    /*modified*/
     ESP_LOGI(TAG, "GATT event handler is called");
    /* If event is register event, store the gatts_if for each profile */
    if (event == ESP_GATTS_REG_EVT) {
        if (param->reg.status == ESP_GATT_OK) {
            gl_profile_tab[param->reg.app_id].gatts_if = gatts_if;
        } else {
            ESP_LOGI(TAG, "Reg app failed, app_id %04x, status %d",
                    param->reg.app_id,
                    param->reg.status);
            return;
        }
    }

    /* If the gatts_if equal to profile A, call profile A cb handler,
     * so here call each profile's callback */
    do {
        int idx;
        for (idx = 0; idx < PROFILE_NUM; idx++) {
            if (gatts_if == ESP_GATT_IF_NONE || /* ESP_GATT_IF_NONE, not specify a certain gatt_if, need to call every profile cb function */
                    gatts_if == gl_profile_tab[idx].gatts_if) {
                if (gl_profile_tab[idx].gatts_cb) {
                    gl_profile_tab[idx].gatts_cb(event, gatts_if, param);
                }
            }
        }
    } while (0);
}


/**
 * @brief Main application entry point.
 */
void app_main(void) {
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    gpio_reset_pin(LIGHT_GPIO);
    gpio_set_direction(LIGHT_GPIO, GPIO_MODE_OUTPUT);

    ESP_ERROR_CHECK(esp_bt_controller_mem_release(ESP_BT_MODE_CLASSIC_BT));

    esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_bt_controller_init(&bt_cfg));
    ESP_ERROR_CHECK(esp_bt_controller_enable(ESP_BT_MODE_BLE));

    ESP_ERROR_CHECK(esp_bluedroid_init());
    ESP_ERROR_CHECK(esp_bluedroid_enable());

    ESP_ERROR_CHECK(esp_ble_gatts_register_callback(gatts_profileA_event_handler));
    ESP_ERROR_CHECK(esp_ble_gap_register_callback(gap_event_handler));
    ESP_ERROR_CHECK(esp_ble_gatts_app_register(PROFILE_APP_ID));


    esp_ble_auth_req_t auth_req = ESP_LE_AUTH_REQ_SC_MITM_BOND;
    esp_ble_io_cap_t iocap      = ESP_IO_CAP_OUT; // Or ESP_IO_CAP_NONE if headless
    uint8_t key_size            = 16;
    uint8_t init_key            = ESP_BLE_ENC_KEY_MASK | ESP_BLE_ID_KEY_MASK;
    uint8_t rsp_key             = ESP_BLE_ENC_KEY_MASK | ESP_BLE_ID_KEY_MASK;

    esp_ble_gap_set_security_param(ESP_BLE_SM_AUTHEN_REQ_MODE, &auth_req, sizeof(uint8_t));
    esp_ble_gap_set_security_param(ESP_BLE_SM_IOCAP_MODE, &iocap, sizeof(uint8_t));
    esp_ble_gap_set_security_param(ESP_BLE_SM_MAX_KEY_SIZE, &key_size, sizeof(uint8_t));
    esp_ble_gap_set_security_param(ESP_BLE_SM_SET_INIT_KEY, &init_key, sizeof(uint8_t));
    esp_ble_gap_set_security_param(ESP_BLE_SM_SET_RSP_KEY, &rsp_key, sizeof(uint8_t));
}

