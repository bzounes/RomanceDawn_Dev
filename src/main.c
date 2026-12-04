#include "led_strip.h"
#include "driver/i2c_master.h"
#include "driver/i2c_slave.h"
#include "mpu6050.h"
#include "esp_log.h"
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/gptimer.h"
#include <inttypes.h>
#include "esp_chip_info.h"
#include "esp_flash.h"
#include "esp_mac.h"
#include "esp_system.h"
#include "esp_timer.h"
#include <math.h>

#define LED_PIN 5
#define MAX_LED 60
#define TAG "RENDER_TEST"

#define I2C_MASTER_SCL_IO 22      /*!< gpio number for I2C master clock */
#define I2C_MASTER_SDA_IO 21      /*!< gpio number for I2C master data  */
#define I2C_MASTER_NUM I2C_NUM_0  /*!< I2C port number for master dev */
#define I2C_MASTER_FREQ_HZ 100000 /*!< I2C master clock frequency */
#define I2C_MASTER_TX_BUF_DISABLE   0                           /*!< I2C master doesn't need buffer */
#define I2C_MASTER_RX_BUF_DISABLE   0                           /*!< I2C master doesn't need buffer */
#define I2C_MASTER_TIMEOUT_MS       1000

#define GRAV_LP_ALPHA 0.9
#define TWIST_THR 1.1
#define TILT_THR 5
#define MIN_RUN_TWIST 1
#define MIN_RUN_TILT 1

#define US_TO_S(x) ((x)/1000000.0)


static void i2c_master_init(i2c_master_bus_handle_t *bus_handle)
{
    i2c_master_bus_config_t bus_config = {
        .i2c_port = I2C_MASTER_NUM,
        .sda_io_num = I2C_MASTER_SDA_IO,
        .scl_io_num = I2C_MASTER_SCL_IO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    i2c_new_master_bus(&bus_config, bus_handle);
}

static void i2c_dev_init(i2c_master_bus_handle_t *bus_handle, i2c_master_dev_handle_t *dev_handle, uint16_t addr)
{

    i2c_device_config_t dev_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = addr,
        .scl_speed_hz = I2C_MASTER_FREQ_HZ,
    };

    i2c_master_bus_add_device(*bus_handle, &dev_config, dev_handle);
}

static void i2c_sensor_mpu6050_init(i2c_master_dev_handle_t *dev_handle, mpu6050_handle_t *mpu, uint16_t addr)
{
    esp_err_t ret;
    ESP_LOGI(TAG,"Initialing Device at address: %x", addr);
    *mpu = mpu6050_create(dev_handle, addr);

    ret = mpu6050_config(*mpu, ACCE_FS_8G, GYRO_FS_2000DPS);

    ret = mpu6050_wake_up(*mpu);
}

typedef struct {
    int timer_group;
    int timer_idx;
    int alarm_interval;
    bool auto_reload;
} timer_info_t;

typedef struct {
    timer_info_t info;
    uint64_t timer_counter_value;
} timer_event_t;

typedef struct 
{
    uint8_t r;
    uint8_t g;
    uint8_t b;
}RGB ;

typedef struct 
{
    float gsx;
    float gsy;
    float gsz;
} g_vector_t;

typedef struct
{
    float fangle;
    uint8_t frun;
    float fmag;
    float gangle;
    uint8_t grun;
    float gmag;
    g_vector_t lastAcc;
} rot_ang_t;

QueueHandle_t angleQueue;


void PrintBoardInfo(void)
{
    char *tag = "BOARD_INFO";
    esp_chip_info_t chip_info;
    uint32_t flash_size;
    uint8_t mac[6];

    // 1. Get Chip Info
    esp_chip_info(&chip_info);
    ESP_LOGI(tag,"Target: %s\n", CONFIG_IDF_TARGET);
    ESP_LOGI(tag,"Cores: %d\n", chip_info.cores);
    ESP_LOGI(tag,"Silicon Revision: v%d.%d\n", chip_info.revision / 100, chip_info.revision % 100);
    ESP_LOGI(tag,"Features: WiFi%s%s%s\n",
           (chip_info.features & CHIP_FEATURE_BT) ? "/BT" : "",
           (chip_info.features & CHIP_FEATURE_BLE) ? "/BLE" : "",
           (chip_info.features & CHIP_FEATURE_IEEE802154) ? "/802.15.4" : "");

    // 2. Get Flash Size
    if (esp_flash_get_size(NULL, &flash_size) == ESP_OK) {
        ESP_LOGI(tag,"Flash Size: %" PRIu32 " MB (%s)\n",
               flash_size / (1024 * 1024),
               (chip_info.features & CHIP_FEATURE_EMB_FLASH) ? "embedded" : "external");
    }

    // 3. Get Base MAC Address & Free Heap
    esp_read_mac(mac, ESP_MAC_WIFI_STA);
    ESP_LOGI(tag,"MAC Address: %02X:%02X:%02X:%02X:%02X:%02X\n", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    ESP_LOGI(tag,"Free Heap: %" PRIu32 " bytes\n", esp_get_free_heap_size());
    ESP_LOGI(tag,"IDF Version: %s\n", esp_get_idf_version());
}

RGB ScaleBrightness(const RGB *color, float scale)
{
    RGB output = {(uint8_t)(color->r * scale),(uint8_t)(color->g * scale),(uint8_t)(color->b * scale)};
    return output;
}

RGB lerp(const  RGB *start, const  RGB *end, float t)
{
    uint8_t r = (uint8_t)(start->r + t *((float)end->r - (float)start->r));
    uint8_t g = (uint8_t)(start->g + t *((float)end->g - (float)start->g));
    uint8_t b = (uint8_t)(start->b + t *((float)end->b - (float)start->b));
    //ESP_LOGI("LERP","R: %d G: %d B:%d", r, g, b);
     RGB output = {r,g,b};
    return output;
}

void ChangeRotationPosition(float *axis, float delta)
{
    //ESP_LOGI(TAG,"Current Axis: %f , Delta: %f", *axis, delta);
    *axis += delta;
    if (*axis > 360.0f)
    {
        *axis -= 360.0f;
    }
    else if (*axis < 0.0f)
    {
        *axis += 360.0f;
    }
}

uint8_t ProcessMpuFrame(mpu6050_acce_value_t const *acce, mpu6050_gyro_value_t const *gyro, g_vector_t *gvec, rot_ang_t *rot, int64_t dt)
{

    // returns bitmask: 0x01 twist, 0x02 tilt, 0x04 flip-over
    float fax = acce->acce_x, fay = acce->acce_y, faz = acce->acce_z;
    float wx = gyro->gyro_x, wy = gyro->gyro_y, wz = gyro->gyro_z;

    float amag = sqrtf(fax * fax + fay * fay + faz * faz);
    if (amag < 0.95f || amag > 1.05f)
        return 0x00; // accel not trustworthy as gravity right now
    
    float ghx = fax / amag, ghy = fay / amag, ghz = faz / amag; // gravity unit vector

    // smooth gravity vector
    gvec->gsx = GRAV_LP_ALPHA * gvec->gsx + (1 - GRAV_LP_ALPHA) * ghx;
    gvec->gsy = GRAV_LP_ALPHA * gvec->gsy + (1 - GRAV_LP_ALPHA) * ghy;
    gvec->gsz = GRAV_LP_ALPHA * gvec->gsz + (1 - GRAV_LP_ALPHA) * ghz;
    // --- twist: signed rotation about gravity ---
    float twistRate = wx * gvec->gsx + wy * gvec->gsy + wz * gvec->gsz; // deg/s

    /*
    // --- tilt: magnitude of how gravity direction changes
    float tiltRate = 0;
    if (rot->lastAcc.gsx != 0 && rot->lastAcc.gsy != 0 && rot->lastAcc.gsz != 0)
    {
        float hx = (gvec->gsx - rot->lastAcc.gsx)/US_TO_S(dt);
        float hy = (gvec->gsx- rot->lastAcc.gsy)/US_TO_S(dt);
        float hz = (gvec->gsx - rot->lastAcc.gsz)/US_TO_S(dt);
        tiltRate = hx + hy + hz; // deg/s, unsigned
    }
    rot->lastAcc = *gvec;
    */
    //ESP_LOGI(TAG, "Twist Rate: %f , Flip Rate: %f, Time (us): %lld", twistRate, tiltRate, dt);

    uint8_t dStat = 0x00;

    if (fabsf(twistRate) > TWIST_THR)
    {
        rot->grun++;
        if (rot->grun >= MIN_RUN_TWIST)
        {
            rot->gmag = twistRate * US_TO_S(dt);
            ChangeRotationPosition(&rot->gangle, rot->gmag); // signed -> tracks CW/CCW
            dStat |= 0x01;
        }
    }
    else
    {
        rot->grun = 0;
    }
    /*
    if (tiltRate > TILT_THR)
    {
        rot->frun++;
        if (rot->frun >= MIN_RUN_TILT)
        {
            rot->fmag += tiltRate * US_TO_S(dt); // total tilt travel (no direction)
            ChangeRotationPosition(&rot->fangle, rot->fmag);
            dStat |= 0x02;
        }
    }
    else
    {
        rot->frun = 0;
    }
    */
    return dStat;
}

bool CompareRGB(const RGB *test, const RGB *target)
{
    if (
        test->r == target->r &&
        test->g == target->g &&
        test->b == target->b)
    {
        return true;
    }
    return false;
}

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
     //struct RGB xMax[4] = {red, green, yellow, blue};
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

        /*
        for(uint8_t pixs = 0; pixs < 11; pixs++)
        {
            int64_t start_us = esp_timer_get_time();
            //led_strip_clear(strip);
            for(float ldx = 0.0; ldx <= 1.0; ldx += 0.01)
            {
                RGB colorScale = lerp(&colorLib[pixs], pixs == 11 ? &colorLib[0] : &colorLib[pixs + 1], ldx);
                colorScale = ScaleBrightness(&colorScale, 0.45);
                for(uint8_t idx = 0; idx < MAX_LED; idx++)
                {   
                    led_strip_set_pixel(strip, idx, colorScale.r, colorScale.g, colorScale.b);
                }
                led_strip_refresh(strip);
                colorScale = lerp(&colorScale, pixs == 11 ? &colorLib[0] : &colorLib[pixs + 1], ldx);
            }
            int64_t elapsed_us = esp_timer_get_time() - start_us;
            ESP_LOGI(TAG, "Time to transition for color %d: %lld us", pixs, (long long)elapsed_us);
            //vTaskDelay(pdMS_TO_TICKS(50));
        }
        */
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
    // For debugging print out board info
    PrintBoardInfo();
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
     /*
    while (true)
     {
        for (float brt = 1; brt > 0; brt -= 0.025)
        {
            uint8_t count = 0;
            for(uint8_t pixs = 0; pixs < 12; pixs++)
            {
                int64_t start_us = esp_timer_get_time();
                //led_strip_clear(strip);
                count = pixs;
                for(uint8_t idx = 0; idx < MAX_LED; idx++)
                {   
                    struct RGB colorScale = ScaleBrightness(&colorLib[count], brt);
                    led_strip_set_pixel(strip, idx, colorScale.r, colorScale.g, colorScale.b);
                    if(++count > 11)
                    {
                        count = 0;
                    }
                }
                led_strip_refresh(strip);
                int64_t elapsed_us = esp_timer_get_time() - start_us;
                ESP_LOGI(TAG, "Time to render %d pixels at brightness %f : %lld us", pixs, brt, (long long)elapsed_us);
                vTaskDelay(pdMS_TO_TICKS(50));
            }
        }
     }
        */
}