//
// main.c
// Brenden Zounes
// 12/3/2026
//

#include "led_strip.h"
#include "led_control.h"
#include "gestures.h"
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include <inttypes.h>
#include "esp_log.h"
#include "esp_timer.h"

#define TAG "RENDER_TEST"

QueueHandle_t angleQueue;

TaskHandle_t led_task_hdl = NULL;
void LedTask(void *pvParameters)
{
    led_strip_handle_t strip;
    led_strip_config_t strip_config = {};
    led_strip_rmt_config_t rmt_config = {};
    strip_config.strip_gpio_num = LED_PIN;
    strip_config.max_leds = MAX_LED;
    strip_config.led_model = LED_MODEL_WS2812;
    rmt_config.resolution_hz = 10 * 1000 * 1000; // 10 MHz

        esp_err_t ret = led_strip_new_rmt_device(&strip_config, &rmt_config, &strip);

        if (ret != ESP_OK)
        {
            ESP_LOGE(TAG, "Failed to init LED strip: %s",
                     esp_err_to_name(ret));
        }
        else
        {
            ESP_LOGI(TAG, "LED strip initialized");
        }
    
    RGB red = {255,0,0};
    RGB orange = {255,125,0};
    RGB yellow = {255,255,0};
    RGB sGreen = {125,255,0};
    RGB green = {0,255,0};
    RGB turq = {0,255,125};
    RGB cyan = {0,255,255};
    RGB ocean = {0,125,255};
    RGB blue = {0,0,255};
    RGB violet = {125,0,255};
    RGB magenta = {255,0,255};
    RGB rasp = {255,0,124};
    RGB colorLib[12] = {red, orange, yellow, sGreen, green, turq, cyan, ocean, blue, violet, magenta, rasp};
    rot_ang_t data;
    uint8_t sel = 0;
    float phase = 0;
    RGB *startClr;
    RGB *targClr;
    RGB clrTarget;
    while (true)
     {
        if (xQueueReceive(angleQueue, &data, portMAX_DELAY) == pdPASS)
        {
            sel = (int)(data.gangle/30.0);
            phase = (float)((int)data.gangle % 30)/30.0;
            ESP_LOGI(TAG,"MPU Data Received - Sel: %d, Phase: %.2f", sel, phase);
            startClr = &colorLib[sel];
            if (sel >= 11)
            {
                targClr = &colorLib[0];
            }
            else
            {
                targClr = &colorLib[sel + 1];
            }
            clrTarget = lerp(startClr, targClr, phase);
            //scale color
            clrTarget = ScaleBrightness(&clrTarget, 0.5);
            for(uint8_t idx = 0; idx < MAX_LED; idx++)
            {   
                led_strip_set_pixel(strip, idx, clrTarget.r, clrTarget.g, clrTarget.b);
            }
            led_strip_refresh(strip);
        }
    }
     
}

TaskHandle_t mpu_task_hdl = NULL;
void MpuTask(void *pvParameters)
{
    i2c_master_bus_handle_t bus_handle;
    i2c_master_dev_handle_t dev_handle;
    mpu6050_handle_t mpu6050 = NULL;
    // Initalize the i2c bus
    i2c_master_init(&bus_handle);
    // Initialize the bus for the first senso
    i2c_dev_init(&bus_handle, &dev_handle, MPU6050_I2C_ADDRESS);
    // Initializae the bus for the second sensor
    ESP_LOGI(TAG, "I2C initialized successfully");
    // Initalize first accelerometer
    i2c_sensor_mpu6050_init(&dev_handle, &mpu6050, MPU6050_I2C_ADDRESS);
    uint8_t mpu6050_deviceid;
    mpu6050_get_deviceid(mpu6050, &mpu6050_deviceid);
    ESP_LOGI(TAG,"MPU6050 Initialized for device: %x", mpu6050_deviceid);
    mpu6050_acce_value_t acce;
    mpu6050_gyro_value_t gyro;
    mpu6050_temp_value_t temp;
    g_vector_t gvec = {0.0, 0.0, 0.0};
    rot_ang_t rot = {0.0, 0, 0.0, 0.0, 0, 0.0, {0.0, 0.0, 0.0}};
    int64_t start_us;
    int64_t elapsed_us;
    int64_t rStart_us = esp_timer_get_time();
    int64_t rElapsed_us;
    uint8_t gest = 0x00;
    while(true)
    { 
        // Read from device 1
        start_us = esp_timer_get_time();
        mpu6050_get_acce(mpu6050, &acce);
        mpu6050_get_gyro(mpu6050, &gyro);
        mpu6050_get_temp(mpu6050, &temp);
        rElapsed_us = esp_timer_get_time() - rStart_us;
        rStart_us = esp_timer_get_time();
        gest = ProcessMpuFrame(&acce, &gyro, &gvec, &rot, rElapsed_us);
        elapsed_us = esp_timer_get_time() - start_us;
        //send new angle to message queue
        if (xQueueSend(angleQueue, &rot, pdMS_TO_TICKS(10)) != pdPASS)
        {
            ESP_LOGI(TAG,"Message Queue is Full!");
        } 
        if (true)
        {
            ESP_LOGI(TAG, "Process Time: %lld - Gesture: %x, Twist Angle: %.2f, Tilt Angle: %.2f", elapsed_us, gest, rot.gangle, rot.fangle);
        }
        if (false)
        {
            ESP_LOGI(TAG, "%lld, %.2f, %.2f, %.2f, %.2f, %.2f, %.2f, %.2f",elapsed_us, acce.acce_x, acce.acce_y, acce.acce_z, gyro.gyro_x, gyro.gyro_y, gyro.gyro_z, temp.temp);
        }
        
        if (false)
        {
            ESP_LOGI(TAG, "Device 1 Read time: %lld us - acce_x:%.2f, acce_y:%.2f, acce_z:%.2f, gyro_x:%.2f, gyro_y:%.2f, gyro_z:%.2f, t:%.2f",elapsed_us, acce.acce_x, acce.acce_y, acce.acce_z, gyro.gyro_x, gyro.gyro_y, gyro.gyro_z, temp.temp);
        }
        //vTaskDelay(pdMS_TO_TICKS(50));
    }
}



void app_main() 
{
    // create message queue to send angle data to be rendered
    angleQueue = xQueueCreate(10, sizeof(rot_ang_t));
    // create mpu task
    xTaskCreatePinnedToCore(
        MpuTask,     // Task function
        "MpuTask",       // Task name
        4096,          // Stack size in bytes
        NULL,          // Parameters
        1,             // Priority
        &mpu_task_hdl,  // Task handle
        0              // Core ID (0 or 1)
    );
    // create LED task
    xTaskCreatePinnedToCore(
        LedTask,     // Task function
        "LedTask",       // Task name
        4096,          // Stack size in bytes
        NULL,          // Parameters
        2,             // Priority
        &led_task_hdl,  // Task handle
        0              // Core ID (0 or 1)
    );
}