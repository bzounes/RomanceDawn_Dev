//
// ble.c
// Brenden Zounes
// 12/4/2026
//

#include "ble.h"
#include <string.h>
#include "host/ble_hs.h"

uint16_t imu_val_handle;
int16_t conn = BLE_HS_CONN_HANDLE_NONE;
volatile bool subscribed;

const char LOCAL_TAG[] = "BLE";
const char DEVICE_NAME[] = "RomanceDawn_V2";

// Service UUID:        A1B2C3D4-E5F6-7890-ABCD-EF1234567890
// Characteristic UUID: A1B2C3D4-E5F6-7890-ABCD-EF1234567891
// Stored little-endian as required by NimBLE.
static const ble_uuid128_t kSvcUuid = BLE_UUID128_INIT(
        0x90, 0x78, 0x56, 0x34, 0x12, 0xef, 0xcd, 0xab,
        0x90, 0x78, 0xf6, 0xe5, 0xd4, 0xc3, 0xb2, 0xa1);

static const ble_uuid128_t kChrUuid = BLE_UUID128_INIT(
        0x91, 0x78, 0x56, 0x34, 0x12, 0xef, 0xcd, 0xab,
        0x90, 0x78, 0xf6, 0xe5, 0xd4, 0xc3, 0xb2, 0xa1);

static int imu_access_cb(uint16_t c, uint16_t a,
                         struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    return BLE_ATT_ERR_UNLIKELY;
}
// Must be static — NimBLE holds a pointer to this table after registration.
static const struct ble_gatt_chr_def kGattChrs[] = {
        {
        .uuid = &kChrUuid.u,
        .access_cb = OnGATTWrite,
        .arg = nullptr,
        .descriptors = nullptr,
        .flags = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP | BLE_GATT_CHR_F_NOTIFY,
        .min_key_size = 0,
        .val_handle = &imu_val_handle,
        .cpfd = NULL,
        },

        {
        // null terminator — all fields explicit to satisfy
        .uuid = nullptr,
        .access_cb = nullptr,
        .arg = nullptr,
        .descriptors = nullptr,
        .flags = 0,
        .min_key_size = 0,
        .val_handle = nullptr,
        .cpfd = NULL,
        }};

static const struct ble_gatt_svc_def kGattSvcs[] = {
        {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &kSvcUuid.u,
        .includes = nullptr,
        .characteristics = kGattChrs,
        },
        {
        // null terminator
        .type = BLE_GATT_SVC_TYPE_END,
        .uuid = nullptr,
        .includes = nullptr,
        .characteristics = nullptr,
        }};

static ble_state_t ble_state = 
{
    .advertising = 0
};

void BLEInit(void)
{
    ESP_ERROR_CHECK(nimble_port_init());
    ble_hs_cfg.sync_cb = OnSync; 
    ble_hs_cfg.reset_cb = OnReset; 
    ble_svc_gap_init();
    ESP_LOGI(LOCAL_TAG, "Initalized GAP Service");
    ble_svc_gatt_init();
    ESP_LOGI(LOCAL_TAG, "Initalized GATT Service");
    
    int rc = ble_gatts_count_cfg(kGattSvcs);
    ESP_LOGI(LOCAL_TAG, "initalize GATT count");
    assert(rc == 0);
    rc = ble_gatts_add_svcs(kGattSvcs);
    ESP_LOGI(LOCAL_TAG, "GATT service added");
    assert(rc == 0);

    ble_svc_gap_device_name_set(DEVICE_NAME);
    ESP_LOGI(LOCAL_TAG, "Set Device Name");

    nimble_port_freertos_init(BLETask);
    ESP_LOGI(LOCAL_TAG, "BLE initialized");
    StartAdvertising();
}

void StartAdvertising(void)
{
    struct ble_hs_adv_fields fields = {};
    fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    fields.name = (const uint8_t *)DEVICE_NAME;
    fields.name_len = strlen(DEVICE_NAME);
    fields.name_is_complete = 1;

    int rc = ble_gap_adv_set_fields(&fields);
    if (rc != 0)
    {
        ESP_LOGE(LOCAL_TAG, "adv_set_fields error: %d", rc);
        return;
    }

    struct ble_gap_adv_params adv_params = {};
    adv_params.conn_mode = BLE_GAP_CONN_MODE_UND;
    adv_params.disc_mode = BLE_GAP_DISC_MODE_GEN;
    adv_params.itvl_min = BLE_GAP_ADV_ITVL_MS(500);
    adv_params.itvl_max = BLE_GAP_ADV_ITVL_MS(1000);

    rc = ble_gap_adv_start(BLE_OWN_ADDR_PUBLIC, NULL, BLE_HS_FOREVER,
                            &adv_params, OnGapEvent, NULL);
    if (rc != 0 && rc != BLE_HS_EALREADY)
    {
        ESP_LOGE(LOCAL_TAG, "adv_start error: %d", rc);
        return;
    }
    ESP_LOGI(LOCAL_TAG, "Advertising started");
    ble_state.advertising = 1;
}

void StopAdvertising(void)
{
    if (!ble_gap_adv_active())
    {
        ble_state.advertising = 0;
        return;
    }
    int rc = ble_gap_adv_stop();
    if (rc != 0 && rc != BLE_HS_EALREADY)
    {
        ESP_LOGE(LOCAL_TAG, "adv_stop error: %d", rc);
        return;
    }
    ESP_LOGI(LOCAL_TAG, "Advertising stopped");
    ble_state.advertising = 0;
}

void ToggleAdvertising(void)
{
    if(ble_state.advertising)
    {
        StopAdvertising();
    }
    else
    {
        StartAdvertising();
    }
}
// GATT write handler
int OnGATTWrite(uint16_t conn_handle, uint16_t attr_handle,
                                struct ble_gatt_access_ctxt *ctxt, void *arg)
    {
        if (ctxt->op != BLE_GATT_ACCESS_OP_WRITE_CHR)
        {
            return 0;
        }

        if (OS_MBUF_PKTLEN(ctxt->om) < 1)
        {
            return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
        }
        uint16_t dataLen = OS_MBUF_PKTLEN(ctxt->om);
        uint8_t dataBuf[dataLen];
        os_mbuf_copydata(ctxt->om, 0, dataLen, dataBuf);
        ESP_LOGI(LOCAL_TAG, "Received Bytes: ");
        ESP_LOG_BUFFER_HEX_LEVEL(LOCAL_TAG, dataBuf, dataLen, ESP_LOG_INFO);
        return 0;
    }


// GAP event handler
int OnGapEvent(struct ble_gap_event *event, void *arg)
{
    switch (event->type)
    {
    case BLE_GAP_EVENT_CONNECT:
        if (event->connect.status == 0)
        {
             conn = event->connect.conn_handle;
            ESP_LOGI(LOCAL_TAG, "Client connected (conn=%d)", event->connect.conn_handle);
            ToggleAdvertising();
        }
        else
        {
            ESP_LOGW(LOCAL_TAG, "Connection failed (%d), re-advertising", event->connect.status);
            StartAdvertising();
        }
        break;

    case BLE_GAP_EVENT_DISCONNECT:
        ESP_LOGI(LOCAL_TAG, "Client disconnected (reason=%d), re-advertising",
                    event->disconnect.reason);
        conn = BLE_HS_CONN_HANDLE_NONE;
        StartAdvertising();
        break;

    case BLE_GAP_EVENT_ADV_COMPLETE:
        ESP_LOGI(LOCAL_TAG, "Advertising window complete, restarting");
        StartAdvertising();
        break;
    
    case BLE_GAP_EVENT_SUBSCRIBE:
        if (event->subscribe.attr_handle == imu_val_handle)
            subscribed = event->subscribe.cur_notify;
        break;
        
    case BLE_GAP_EVENT_MTU:
        ESP_LOGI("ble", "MTU = %d", event->mtu.value);
        break;

    default:
        break;
    }
    return 0;
}

void OnReset(int reason)
{
    ESP_LOGE(LOCAL_TAG, "BLE host reset (reason=%d)", reason);
}

void OnSync(void)
{
    ESP_LOGI(LOCAL_TAG, "BLE host synced");
}

void BLETask(void *param)
{
    nimble_port_run();
    nimble_port_freertos_deinit();
}