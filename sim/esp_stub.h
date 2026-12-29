//
// esp_stub.h
// Stand-ins for the parts of ESP-IDF, FreeRTOS and NimBLE that the firmware uses,
// so main.c can be compiled on a computer. simulate.py points every ESP header
// listed in STUB_HEADERS at this file.
//
#ifndef ESP_STUB_H
#define ESP_STUB_H

#include <inttypes.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// --- errors, logging, clock, random ---
typedef int esp_err_t;
#define ESP_OK 0
#define ESP_FAIL -1
#define ESP_ERR_INVALID_RESPONSE 0x108
static inline const char *esp_err_to_name(esp_err_t e) { return e == ESP_OK ? "ESP_OK" : "ESP_FAIL"; }

extern bool sim_log; // set by --log
#define SIM_LOG(level, tag, fmt, ...) \
    do { if (sim_log) fprintf(stderr, level " (%s) " fmt "\n", tag, ##__VA_ARGS__); } while (0)
#define ESP_LOGE(tag, ...) SIM_LOG("E", tag, __VA_ARGS__)
#define ESP_LOGW(tag, ...) SIM_LOG("W", tag, __VA_ARGS__)
#define ESP_LOGI(tag, ...) SIM_LOG("I", tag, __VA_ARGS__)
#define ESP_LOGD(tag, ...) SIM_LOG("D", tag, __VA_ARGS__)
#define ESP_LOGV(tag, ...) SIM_LOG("V", tag, __VA_ARGS__)

int64_t esp_timer_get_time(void);
uint32_t esp_random(void);

// --- FreeRTOS ---
typedef uint32_t TickType_t;
typedef int BaseType_t;
typedef void *TaskHandle_t;
typedef void *SemaphoreHandle_t;
typedef struct sim_queue *QueueHandle_t;
#define pdTRUE 1
#define pdPASS 1
#define pdFALSE 0
#define pdFAIL 0
#define portMAX_DELAY 0xffffffffu
#define portTICK_PERIOD_MS 1
#define pdMS_TO_TICKS(ms) ((ms) / portTICK_PERIOD_MS)
#define pdTICKS_TO_MS(t) ((t) * portTICK_PERIOD_MS)
#define configMAX_PRIORITIES 25
static inline int xPortGetCoreID(void) { return 1; }
void vTaskDelay(TickType_t ticks);
void vTaskDelete(TaskHandle_t task);
BaseType_t xTaskCreatePinnedToCore(void (*fn)(void *), const char *name, uint32_t stack, void *arg,
                                   unsigned prio, TaskHandle_t *hdl, int core);
SemaphoreHandle_t xSemaphoreCreateBinary(void);
BaseType_t xSemaphoreTake(SemaphoreHandle_t sem, TickType_t wait);
BaseType_t xSemaphoreGive(SemaphoreHandle_t sem);
QueueHandle_t xQueueCreate(unsigned len, unsigned item_size);
BaseType_t xQueueSend(QueueHandle_t q, const void *item, TickType_t wait);
BaseType_t xQueueReceive(QueueHandle_t q, void *item, TickType_t wait);

// used by the timing stats, which compile but never run here
typedef struct { uint32_t ulRunTimeCounter; } TaskStatus_t;
typedef enum { eReady = 1 } eTaskState;
typedef int portMUX_TYPE;
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(mux) ((void)(mux))
#define portEXIT_CRITICAL(mux) ((void)(mux))
TaskHandle_t xTaskGetIdleTaskHandleForCore(BaseType_t core);
void vTaskGetInfo(TaskHandle_t task, TaskStatus_t *status, BaseType_t stack, eTaskState state);

// --- LED strip ---
typedef void *led_strip_handle_t;
typedef enum { LED_MODEL_WS2812 = 0, LED_MODEL_SK6812, LED_MODEL_WS2811 } led_model_t;
typedef struct { int strip_gpio_num; uint32_t max_leds; led_model_t led_model; } led_strip_config_t;
typedef struct { uint32_t resolution_hz; size_t mem_block_symbols; } led_strip_rmt_config_t;
esp_err_t led_strip_new_rmt_device(const led_strip_config_t *c, const led_strip_rmt_config_t *r, led_strip_handle_t *out);
esp_err_t led_strip_set_pixel(led_strip_handle_t s, uint32_t idx, uint32_t r, uint32_t g, uint32_t b);
esp_err_t led_strip_refresh(led_strip_handle_t s);
esp_err_t led_strip_clear(led_strip_handle_t s);

// --- drivers: types only, the sensor is replaced by the motion file ---
typedef int gpio_num_t;
typedef void (*gpio_isr_t)(void *);
typedef void *i2c_master_bus_handle_t;
typedef void *i2c_master_dev_handle_t;
esp_err_t i2c_master_bus_reset(i2c_master_bus_handle_t bus);

// --- BLE: only what imu_notify() needs ---
#define BLE_HS_ENOTCONN 7
#define BLE_HS_EMSGSIZE 4
#define BLE_HS_ENOMEM 6
struct os_mbuf;
void BLEInit(void);
int ble_att_mtu(uint16_t conn);
struct os_mbuf *ble_hs_mbuf_from_flat(const void *data, uint16_t len);
int ble_gatts_notify_custom(uint16_t conn, uint16_t handle, struct os_mbuf *om);

#endif
