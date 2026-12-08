//
// ble.h
// Brenden Zounes
// 12/4/2026
//
#ifndef BLE_H
#define BLE_H

#include "esp_log.h"
#include "nvs_flash.h"
/* BLE */
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/util/util.h"
#include "console/console.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

#define MAX_BLE_BUFFER 128

typedef struct 
{
    uint8_t advertising;
} ble_state_t;

void BLEInit(void);
void StartAdvertising(void);
void StopAdvertising(void);
void ToggleAdvertising(void);
int OnGATTWrite(uint16_t conn_handle, uint16_t attr_handle,
                                struct ble_gatt_access_ctxt *ctxt, void *arg);
int OnGapEvent(struct ble_gap_event *event, void *arg);
void OnSync(void);
void OnReset(int reason);
void BLETask(void *param);


#endif