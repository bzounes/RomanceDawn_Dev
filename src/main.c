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
#include "palette.h"
#include "ble.h"
#include <sys/time.h>
#include "gestures_engine.h"
#include <math.h>
#include "pattern.h"
#include "grav_map.h"
#include "esp_random.h"

#define SCHED_INTV 5 // wake every 1ms for 1000 hz
#define LED_REF 4 // release every 20 ms for 50 hz
#define MPU_REF 1 // release every 5 ms for 200 hz
#define PKT_SIZE 4
#define SENSOR_MAX_ERRORS 5 // failed reads in a row before the sensor is restarted
#define SENSOR_RETRY_MS 500 // wait between restart attempts

#define IMU_STREAM 0
#define LED_ENABLE 1
#define GEST_ENABLE 1

#define QUEUE_SIZE 5
static SemaphoreHandle_t mpu_sem, led_sem; 

const char TAG[] = "RENDER_TEST";

extern uint16_t imu_val_handle;
extern int16_t conn;
extern volatile bool subscribed;

static RGB clr_flash = {0,0,255};
static RGB brt_flash = {255,255,255};
static RGB tmp_flash = {255,255,0};
static RGB pal_flash = {0,255,255};
static RGB lck_flash = {255,0,0};
static RGB ulk_flash = {0,255,0};

typedef struct __attribute__((__packed__)) {
    int64_t ts;
    int16_t rax, ray, raz;
    int16_t rgx, rgy, rgz;
    float ax, ay, az;
    float gx, gy, gz;
    uint8_t gest;
} imu_sample_t; //45 bytes

typedef struct 
{
    gesture_pos_tracker_t tpos;
    gesture_frame_t frame;
} mpu_msg_t;


static imu_sample_t batch[PKT_SIZE];

QueueHandle_t angleQueue, eventQueue;

int64_t TimeUs(struct timeval *tv_now)
{
    return (int64_t)tv_now->tv_sec * 1000000L + (int64_t)tv_now->tv_usec;
}

// flash color that identifies a twist mode
static RGB *ModeFlash(twist_mode_t mode)
{
    switch (mode)
    {
    case TWIST_BRIGHTNESS:
        return &brt_flash;
    case TWIST_TEMPO:
        return &tmp_flash;
    case TWIST_PALLETE:
        return &pal_flash;
    default:
        return &clr_flash;
    }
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
    rmt_config.mem_block_symbols = 256;   // default is 64 on ESP32

        esp_err_t ret = led_strip_new_rmt_device(&strip_config, &rmt_config, &strip);

        if (ret != ESP_OK)
        {
            ESP_LOGE(TAG, "Failed to init LED strip: %s",
                     esp_err_to_name(ret));
        }
        else
        {
            ESP_LOGI("led", "LED init on core %d", xPortGetCoreID());
        }
    pattern_t **patt_arr = BuildAllPatterns();
    if (patt_arr == NULL)
    {
        while (true)
        {
            ESP_LOGI(TAG,"FAILED TO BUILD ALL PATTERNS");
            vTaskDelay(pdMS_TO_TICKS(1000));
        }
    }
    uint8_t pat_idx = 0;
    // initalize state tracking
    led_state_t led_state = {TWIST_COLOR, false, GetPalette(0), NULL, 0, 0, 0.15, 0.0, 5000000, 
                                esp_timer_get_time(), patt_arr[pat_idx]};
    mpu_msg_t msg = {0};
    gesture_pos_tracker_t data = {0};
    gesture_frame_t frames[QUEUE_SIZE];
    uint8_t fcounter;
    gesture_event_t gest;
    size_t pal_count = PaletteCount();
    Flash flash = {esp_timer_get_time(), 500000, false, &clr_flash};
    int16_t cycle_counter = 0;
    //timing variables
    /*int64_t base_start;
    int64_t base_time;
    int64_t effect_start;
    int64_t effect_time;
    int64_t render_start;
    int64_t render_time;
    int64_t total_time;
    int64_t end_time;*/
    // for draining the queue
    bool angleReady = false;

    while (true)
     {
        xSemaphoreTake(led_sem, portMAX_DELAY);
        //base layer - determine base attributes of the pattern that is running
        //base_start = esp_timer_get_time();
        // drain what is in the queue
        fcounter = 0;
        while (xQueueReceive(angleQueue, &msg, 0) == pdTRUE )
        {
            // add together rotation data
            if (msg.tpos.active )
            {
                data.active = true;
            }
            data.pos = msg.tpos.pos;
            AddGestRot(&data.rot, msg.tpos.rot); // rotation is the sum of the samples
            // concat frame data
            if (fcounter < QUEUE_SIZE)
            {
                frames[fcounter++] = msg.frame;
            }
        }
        if (data.active)
        {
            angleReady = true;
        }
        if (angleReady && LED_ENABLE)
        {
            if (!led_state.locked && data.active && GEST_ENABLE)
            {
                switch (led_state.twist_mode)
                {
                case TWIST_COLOR:
                    switch (led_state.pat->name)
                    {
                    case PNAME_SPARKLE:
                        SparkleUpdateColor((sparkle_param_t *)led_state.pat->params,data.rot.angle );
                        break;
                    case PNAME_FULL:
                        FullUpdateColor((full_param_t *)led_state.pat->params, data.rot.angle);
                        break;
                    default:
                        //TODO
                        break;
                    }
                    break;
                case TWIST_BRIGHTNESS:
                    led_state.brightness += data.rot.angle/720.0f;
                    if (led_state.brightness > BRIGHTNESS_MAX)
                    {
                        led_state.brightness = BRIGHTNESS_MAX;
                    }
                    else if (led_state.brightness < BRIGHTNESS_MIN)
                    {
                        led_state.brightness = BRIGHTNESS_MIN;
                    }
                    break;
                case TWIST_TEMPO:
                    switch (led_state.pat->name)
                    {
                        case PNAME_FIRE:
                            FireAdjutsTempo((fire_param_t *)led_state.pat->params, data.rot.angle);
                            break;
                        case PNAME_ROTATE:
                            RotateAdjustTempo((rotate_param_t *)led_state.pat->params, data.rot.angle);
                            break;
                        case PNAME_SPARKLE:
                            SparkleAdjustTempo((sparkle_param_t *)led_state.pat->params, data.rot.angle);
                            break;
                        case PNAME_SNOW_GLOBE:
                            SnowAdjustTempo((snow_param_t *)led_state.pat->params, data.rot.angle);
                            break;
                        case PNAME_SOLAR:
                            SolarAdjustTempo((solar_param_t *)led_state.pat->params, data.rot.angle);
                            break;
                        case PNAME_LOG_POSE:
                            // one full turn is 10 minutes
                            LogPoseAdjustVoyage((log_pose_param_t *)led_state.pat->params, data.rot.angle*(600.0f/360.0f));
                            break;
                        default:
                            led_state.tempo += (uint64_t)data.rot.angle*1000;
                            if(led_state.tempo > 10000000)
                            {
                                led_state.tempo = 10000000;
                            }
                            else if (led_state.tempo < 30000)
                            {
                                led_state.tempo = 30000;
                            }
                            break;
                    }
                    break;
                case TWIST_PALLETE: 
                    UpdatePos(&led_state.pal_pos, data.rot.angle);
                    led_state.pal_idx = (uint8_t)((led_state.pal_pos*pal_count)/360.0);
                    led_state.palette = GetPalette(led_state.pal_idx);
                    switch(led_state.pat->name)
                    {
                    case PNAME_FULL:
                        FullUpdatePalette(led_state.palette, (full_param_t *)led_state.pat->params);
                        break;
                    case PNAME_SPARKLE:
                        SparkleUpdatePalette(led_state.palette, (sparkle_param_t *)led_state.pat->params);
                        break;
                    case PNAME_ROTATE:
                        RotateUpdatePalette(led_state.palette, (rotate_param_t *)led_state.pat->params);
                        break;
                    default:
                        break;                        
                    }
                    break;               
                default:
                    ESP_LOGI("LED","Working on it");
                    break;
                };
            }
        }
        //effect_start = esp_timer_get_time();

        // effect layer -- effects layered onto the base pattern
        while (xQueueReceive(eventQueue, &gest, 0) == pdTRUE && GEST_ENABLE)
        {
            if (gest == GESTURE_SINGLE_TAP)
            {
                
                flash.t0 = esp_timer_get_time();
                flash.active = true;
                //ESP_LOGI("EFFECT LAYER", "STARTING FLASH");
                if (led_state.locked)
                {
                    led_state.locked = false;
                    flash.clr = &ulk_flash;
                }
                else
                {
                    led_state.locked = true;
                    flash.clr = &lck_flash;
                }
                
            }           
            else if (gest == GESTURE_DOUBLE_TAP && !led_state.locked)
            {
                if (led_state.pat->pdx == 0)
                {
                    led_state.pat->pdx = led_state.pat->pmax;
                }
                led_state.pat->pdx--;
                
                switch (led_state.twist_mode)
                {
                case TWIST_COLOR:
                    led_state.twist_mode = TWIST_BRIGHTNESS;
                    break;
                case TWIST_BRIGHTNESS:
                    if (led_state.pat->pat_type == PATTERN_STATIC)
                    {
                        led_state.twist_mode = TWIST_PALLETE;
                    }
                    else
                    {
                        led_state.twist_mode = TWIST_TEMPO;
                    }
                    break;
                case TWIST_TEMPO:
                    switch (led_state.pat->name)
                    {
                    case PNAME_FULL:
                    case PNAME_ROTATE:
                    case PNAME_SPARKLE:
                        led_state.twist_mode = TWIST_PALLETE;
                        break;
                    default:
                        led_state.twist_mode = TWIST_BRIGHTNESS;
                        break;
                    }
                    break;                   
                case TWIST_PALLETE:
                    led_state.twist_mode = (led_state.pat->name == PNAME_ROTATE) ? TWIST_BRIGHTNESS : TWIST_COLOR;
                    //update the active pattern with the new palette
                    switch(led_state.pat->name)
                    {
                    case PNAME_FULL:
                        FullUpdatePalette(led_state.palette, (full_param_t *)led_state.pat->params);
                        break;
                    case PNAME_SPARKLE:
                        SparkleUpdatePalette(led_state.palette, (sparkle_param_t *)led_state.pat->params);
                        break;
                    case PNAME_ROTATE:
                        RotateUpdatePalette(led_state.palette, (rotate_param_t *)led_state.pat->params);
                        break;
                    default:
                        break;                        
                    }
                    break;
                default:
                    ESP_LOGI("LED","Working on it");
                    break;
                };
                flash.t0 = esp_timer_get_time();
                flash.active = true;
                flash.clr = ModeFlash(led_state.twist_mode);            
            }           
            else if (gest == GESTURE_SHAKE)
            {
                if(!led_state.locked)
                {
                    //chage pattern
                    pat_idx++;
                    if(pat_idx >= PATTERN_COUNT)
                    {
                        pat_idx = 0;
                    }
                    led_state.pat = patt_arr[pat_idx];
                    switch(led_state.pat->name)
                    {
                    case PNAME_FULL:
                        FullUpdatePalette(led_state.palette, (full_param_t *)led_state.pat->params);
                        led_state.twist_mode = TWIST_COLOR;
                        break;
                    case PNAME_SPARKLE:
                        SparkleUpdatePalette(led_state.palette, (sparkle_param_t *)led_state.pat->params);
                        led_state.twist_mode = TWIST_COLOR;
                        break;
                    case PNAME_ROTATE:
                        RotateUpdatePalette(led_state.palette, (rotate_param_t *)led_state.pat->params);
                        led_state.twist_mode = TWIST_BRIGHTNESS;
                        break;
                    default:
                        led_state.twist_mode = TWIST_BRIGHTNESS;
                        break;
                    }
                }
            }
        }
        float k = 0;
        if (flash.active)
        {
            float t = (esp_timer_get_time() - flash.t0) / (float)flash.dur_ms;
            if (t >= 1)
            {
                flash.active = false;
                //ESP_LOGI("COMPOSITE LAYER", "FLASH COMPLETE");
            }
            else
            {
                k = expf(-5*t);
            }
        }

        // render layer - actually updates the leds
        //render_start = esp_timer_get_time();
        if (led_state.pat->pat_type == PATTERN_DYNAMIC) 
        {
            if (led_state.pat->name == PNAME_ROTATE)
            {
                rotate_param_t *params = (rotate_param_t *)led_state.pat->params;
                for (uint8_t idx = 0; idx < 8; idx++)
                {
                    RGB oclr = RotateUpdate(params->phase, idx, params->pal.size, params->pal.pal, cycle_counter, params->period);
                    //if flash active
                    if (flash.active)
                    {
                        oclr = RGBlend(oclr, *flash.clr, k*255);
                    }
                    oclr = ScaleBrightness(&oclr, led_state.brightness);
                    set_segement(strip, idx, oclr);
                }
                cycle_counter++;
                if (cycle_counter >= params->period)
                {
                    cycle_counter = 0;
                    params->phase++;
                    if(params->phase == 8)
                    {
                        params->phase -= led_state.palette.size;
                    }
                }
            }
        }
        else if (led_state.pat->pat_type == PATTERN_GRAVITY)
        {
            for (uint8_t f = 0; f < fcounter; f++)
            {
                gesture_frame_t frame = frames[f];
                if(frame.n >= 0)
                {
                    if(fabsf(frame.amag) <= 1.1)
                    {
                        if (led_state.pat->name == PNAME_FIRE)
                        {
                            ResetLED(strip);
                            fire_param_t *params = (fire_param_t *)led_state.pat->params;
                            float upper_thresh = params->upper + params->mag*sin((2*3.14)*(cycle_counter)/params->period);
                            float mid_thresh = params->mid + params->mag*sin((2*3.14)*(cycle_counter)/params->period);
                            // batch calculate distance from apex
                            float dist;
                            for (uint8_t ldx = 0; ldx < MAX_LED; ldx++)
                            {
                                dist = calc_grav_distance(frame.acce[0], frame.acce[1], frame.acce[2], ldx);
                                RGB fclr = FireRender(params, upper_thresh, mid_thresh, dist);
                                //if flash active
                                if (flash.active)
                                {
                                    fclr = RGBlend(fclr, *flash.clr, k*255);
                                }
                                fclr = ScaleBrightness(&fclr, led_state.brightness);
                                led_strip_set_pixel(strip, ldx, fclr.r, fclr.g, fclr.b);
                                cycle_counter++;
                                if (cycle_counter >= params->period)
                                {
                                    cycle_counter = 0;
                                }
                            }
                        }                        
                    }
                }
            }
        }
        else if (led_state.pat->pat_type == PATTERN_PROCEDUAL)
        {
            if (led_state.pat->name == PNAME_SNOW_GLOBE)
            {
                for (uint8_t f = 0; f < fcounter; f++)
                {
                    gesture_frame_t frame = frames[f];
                    snow_param_t *params = (snow_param_t *)led_state.pat->params;
                    if(frame.n >= 0)
                    {
                        // calculate movement energy
                        float chance = SnowCalcChance(params, &frame);
                        // render the scene
                        for (uint8_t idx = 0; idx < MAX_LED; idx++)
                        {
                            RGB c = SnowRender(params, chance, idx);
                            //if flash active
                            if (flash.active)
                            {
                                c = RGBlend(c, *flash.clr, k*255);
                            }
                            c = ScaleBrightness(&c, led_state.brightness);
                            led_strip_set_pixel(strip, idx, c.r, c.g, c.b);
                        }
                    }
                }
            }
            else if (led_state.pat->name == PNAME_SPARKLE)
            {
                sparkle_param_t *params = (sparkle_param_t *)led_state.pat->params;
                //ESP_LOGI("Sparkle", "Iterating through leds");
                for (uint8_t idx = 0; idx < MAX_LED; idx++)
                { 
                    RGB c;
                    if (led_state.twist_mode == TWIST_PALLETE)
                    {
                        c = SparkleRenderPal(params, idx);
                    }
                    else
                    {
                        c = SparkelRender(params, idx);
                    }
                    if (flash.active)
                    {
                        c = RGBlend(c, *flash.clr, k*255);
                    }
                    c = ScaleBrightness(&c, led_state.brightness);
                    led_strip_set_pixel(strip, idx, c.r, c.g, c.b);                        
                }
            }
            else if (led_state.pat->name == PNAME_LOG_POSE)
            {
                log_pose_param_t *params = (log_pose_param_t *)led_state.pat->params;
                for (uint8_t f = 0; f < fcounter; f++)
                {
                    gesture_frame_t frame = frames[f];
                    if (frame.n >= 0)
                    {
                        LogPoseUpdate((log_pose_param_t *)led_state.pat->params, frame.acce, frame.gyro, frame.jerk, frame.ts);
                    }
                    if (led_state.pat->name == PNAME_LOG_POSE && params->ready)
                    {
                        RGB frame_clr[MAX_LED];
                        //ESP_LOGI("LogPose", "Rendering frame");
                        LogPoseRender(params, frame_clr);
                        for (uint8_t idx = 0; idx < MAX_LED; idx++)
                        {
                            RGB c = frame_clr[idx];
                            if (flash.active)
                            {
                                c = RGBlend(c, *flash.clr, k*255);
                            }
                            c = ScaleBrightness(&c, led_state.brightness);
                            led_strip_set_pixel(strip, idx, c.r, c.g, c.b);
                        }
                    }
                }
            }
        }
        else if (led_state.pat->pat_type == PATTERN_TIME)
        {
            if(led_state.pat->name == PNAME_SOLAR)
            {
                for (uint8_t f = 0; f < fcounter; f++)
                {
                    gesture_frame_t frame = frames[f];
                    solar_param_t *params = (solar_param_t *)led_state.pat->params;
                    
                    if (frame.n >= 0) // use gravity to determine apex
                    {
                        // calculate apex led based on gravity
                        if (!led_state.locked && frame.amag < 1.1)
                        {
                            SolarCalcApex(params, &frame);
                        }
                        float angle_deg = SolarCalcAngle(params);
                        RGB c = SolarBackgroundColor(params, angle_deg);
                        // set led colors and render the scene
                        for (uint8_t idx = 0; idx < MAX_LED; idx++)
                        {
                            RGB cs = SolarRenderScene(params, angle_deg, c, idx);
                            if (flash.active)
                            {
                                cs = RGBlend(cs, *flash.clr, k*255);
                            }
                            cs = ScaleBrightness(&cs, led_state.brightness);
                            led_strip_set_pixel(strip, idx, cs.r, cs.g, cs.b);    
                        }
                        params->phase++;
                        if(params->phase > params->period)
                        {
                            params->phase = 0;
                        }  
                    }
                }                    
            }
        }
        else // PATTERN_STATIC
        {
            if (led_state.pat->name == PNAME_FULL)
            {
                full_param_t *params = (full_param_t *)led_state.pat->params;
                if (led_state.twist_mode == TWIST_PALLETE)
                {         
                    uint8_t cdx = 0;
                    RGB tmp;
                    for(uint8_t idx = 0; idx < MAX_LED; idx++)
                    {

                        tmp = params->pal.pal[cdx++];
                        if (cdx == params->pal.size)
                        {
                            cdx = 0;
                        }
                        if (flash.active)
                        {
                            tmp = RGBlend(tmp, *flash.clr, k*255);
                        }
                        tmp = ScaleBrightness(&tmp, led_state.brightness);
                        led_strip_set_pixel(strip, idx, tmp.r, tmp.g, tmp.b);
                    } 
                }
                else
                {
                    //blend
                    RGB clrOutput = FullRenderColor(params);
                    if (flash.active)
                    {
                        clrOutput = RGBlend(clrOutput, *flash.clr, k*255);
                    }
                    //scale color
                    clrOutput = ScaleBrightness(&clrOutput, led_state.brightness);
                    for(uint8_t idx = 0; idx < MAX_LED; idx++)
                    { 
                        led_strip_set_pixel(strip, idx, clrOutput.r, clrOutput.g, clrOutput.b);
                    }
                }
            }
        }
        uint64_t ct = esp_timer_get_time();
        if (esp_timer_get_time() - led_state.step_start >= led_state.tempo)
        {
            led_state.pat->pdx++;
            led_state.step_start = ct;
        }
        if(led_state.pat->pdx >= led_state.pat->pmax)
        {
            led_state.pat->pdx = 0;
        }
        led_strip_refresh(strip);
        // reset queue flags
        data = (gesture_pos_tracker_t){.active = false, .direction = false, .pos = 0.0, .update_thresh = 0.0, .rot = (gesture_rotation_t){0}};
        angleReady = false;
        //struct timeval tv_now;
        //gettimeofday(&tv_now,NULL); 
        //ESP_LOGI("LED Task","Completed LED task at: %lld", TimeUs(&tv_now));
        // calculate timing
        //end_time = esp_timer_get_time();
        //total_time = end_time - base_start;
        //base_time = effect_start - base_start;
        //effect_time = render_start - effect_start;
        //render_time = end_time - render_start;
        //ESP_LOGI("LED_TASK", "Total Time: %lld Base Time: %lld Effect Time: %lld Render Time: %lld", total_time, base_time, effect_time, render_time);
    }
}

int imu_notify(const void *data, uint16_t len)
{
    if (!subscribed) return BLE_HS_ENOTCONN;
    if (len > ble_att_mtu(conn) - 3) return BLE_HS_EMSGSIZE;

    struct os_mbuf *om = ble_hs_mbuf_from_flat(data, len);
    if (!om) return BLE_HS_ENOMEM;

    // consumes om on success or failure, so don't free it
    return ble_gatts_notify_custom(conn, imu_val_handle, om);
}

// Read one sample. All zeros means the sensor lost power and went back to sleep,
// since gravity always shows up on at least one axis
static esp_err_t ReadSensor(mpu6050_handle_t mpu, mpu6050_acce_value_t *acce, mpu6050_raw_acce_value_t *racce,
                            mpu6050_gyro_value_t *gyro, mpu6050_raw_gyro_value_t *rgyro)
{
    esp_err_t ret = mpu6050_get_acce_and_raw(mpu, acce, racce);
    if (ret != ESP_OK)
    {
        return ret;
    }
    ret = mpu6050_get_gyro_and_raw(mpu, gyro, rgyro);
    if (ret != ESP_OK)
    {
        return ret;
    }
    if (racce->raw_acce_x == 0 && racce->raw_acce_y == 0 && racce->raw_acce_z == 0)
    {
        return ESP_ERR_INVALID_RESPONSE;
    }
    return ESP_OK;
}

// Configure the sensor, retrying until it answers. The lights keep running meanwhile
static void StartSensor(i2c_master_bus_handle_t bus, mpu6050_handle_t mpu)
{
    while (i2c_sensor_mpu6050_config(mpu) != ESP_OK)
    {
        ESP_LOGW(TAG, "Sensor not responding, retrying");
        vTaskDelay(pdMS_TO_TICKS(SENSOR_RETRY_MS));
        i2c_master_bus_reset(bus); // frees a stuck data line
    }
}

TaskHandle_t mpu_task_hdl = NULL;
void MpuTask(void *pvParameters)
{
    i2c_master_bus_handle_t bus_handle;
    i2c_master_dev_handle_t dev_handle;
    mpu6050_handle_t mpu6050 = NULL;
    // Initalize the i2c bus and add the sensor to it
    esp_err_t ret = i2c_master_init(&bus_handle);
    if (ret == ESP_OK)
    {
        ret = i2c_dev_init(&bus_handle, &dev_handle, MPU6050_I2C_ADDRESS);
    }
    if (ret != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to set up I2C: %s. Running without gestures", esp_err_to_name(ret));
        vTaskDelete(NULL);
        return;
    }
    ESP_LOGI(TAG, "I2C initialized successfully");
    // Initalize accelerometer
    mpu6050 = mpu6050_create(&dev_handle, MPU6050_I2C_ADDRESS);
    StartSensor(bus_handle, mpu6050);
    ESP_LOGI(TAG, "MPU6050 initialized");
    mpu6050_acce_value_t acce;
    mpu6050_gyro_value_t gyro;
    mpu6050_raw_acce_value_t racce;
    mpu6050_raw_gyro_value_t rgyro;
    uint8_t counter = 0;
    uint8_t errors = 0;
    // timing variables
    int64_t read_start;
    //int64_t read_time;
    //int64_t gesture_start;
    //int64_t gesture_time;
    //int64_t total_time;
    // initialize gesture engine
    gesture_engine_t eng = {NULL, GESTURE_NONE, NULL, NULL, NULL};
    char buff[20];
    if(init_gesture_engine(&eng) != GESTURE_OK)
    {
        while(true)
        {
            ESP_LOGI(TAG,"FAILED TO INITALIZE GESTURE ENGINE");
            vTaskDelay(pdMS_TO_TICKS(1000));
        }
    }
    ESP_LOGI(TAG,"INITALIZED GESTURE ENGINE");
    while(true)
    { 
        xSemaphoreTake(mpu_sem, portMAX_DELAY);
        // Read from device 1
        read_start = esp_timer_get_time();
        ret = ReadSensor(mpu6050, &acce, &racce, &gyro, &rgyro);
        //read_time = esp_timer_get_time() - read_start;
        if (ret != ESP_OK)
        {
            // skip this sample, and restart the sensor if it keeps failing
            errors++;
            ESP_LOGW(TAG, "Sensor read failed (%d in a row): %s", errors, esp_err_to_name(ret));
            if (errors >= SENSOR_MAX_ERRORS)
            {
                i2c_master_bus_reset(bus_handle);
                StartSensor(bus_handle, mpu6050);
                restart_gesture_engine(&eng); // the gap must not look like a tap
                errors = 0;
            }
            continue;
        }
        errors = 0;
        // proccess data
        //gesture_start = esp_timer_get_time();
        update_engine(&eng, &acce, &gyro, esp_timer_get_time());
        // Send copy of current position struct
        mpu_msg_t msg = {*eng.tpos, *eng.current_frame};
        if (xQueueSend(angleQueue, &msg, pdMS_TO_TICKS(10)) != pdPASS)
        {
            ESP_LOGI(TAG,"Message Queue is Full!");
        }
        if (xQueueSend(eventQueue, &eng.gest, pdMS_TO_TICKS(10)) != pdPASS)
        {
            ESP_LOGI(TAG,"Impulse Message Queue is Full!");
        }
        if (false)
        {
            DecodeGesture(eng.gest, buff, 20);
            ESP_LOGI(TAG, "Position: %6.9f, Gesture: %s", eng.tpos->pos, buff);
        }
        //gesture_time = esp_timer_get_time() - gesture_start;
        if (IMU_STREAM) // for debug. Transmitt BLE packet to a client
        {
            //asemble payload
            imu_sample_t temp = {read_start,
                                racce.raw_acce_x, racce.raw_acce_y, racce.raw_acce_z,
                                rgyro.raw_gyro_x, rgyro.raw_gyro_y, rgyro.raw_gyro_z,
                                acce.acce_x, acce.acce_y, acce.acce_z,
                                gyro.gyro_x, gyro.gyro_y, gyro.gyro_z,
                                (uint8_t)eng.gest};
            batch[counter] = temp;
            counter++;
            if (counter == PKT_SIZE)
            {
                imu_notify(&batch, sizeof(batch));
                counter = 0;
            }
            
        }
        //total_time = esp_timer_get_time() - read_start;
        //ESP_LOGI("MPU_Task","Read Time: %lld Gesture Time: %lld Total Time: %lld", read_time, gesture_time, total_time);
        //struct timeval tv_now;
        //gettimeofday(&tv_now,NULL); 
        //ESP_LOGI("IMU Task","Completed MPU task at: %lld", TimeUs(&tv_now));
    }
}

TaskHandle_t sched_task_hdl = NULL;
void SchedTask(void *pvParameters)
{
    uint16_t count = 1;
    struct timeval tv_now;
    ESP_LOGI("Scheduler", "Starting scheduler");
    xSemaphoreGive(mpu_sem);
    xSemaphoreGive(led_sem);
    while(true)
    {
        //xTaskDelayUntil(&last_wake, period);
        vTaskDelay(pdMS_TO_TICKS(SCHED_INTV));
        if (count % (MPU_REF) == 0)
        {
            //release mpu task
            //gettimeofday(&tv_now, NULL);
            //ESP_LOGI("Scheduler","Sched Count: %d Releasing MPU Task at: %lld", count, TimeUs(&tv_now));
            xSemaphoreGive(mpu_sem);
        }
        if (count % (LED_REF) == 0)
        {
            //release LED task
            //gettimeofday(&tv_now, NULL);
            //ESP_LOGI("Scheduler","Sched Count: %d Releasing LED Task at: %lld", count, TimeUs(&tv_now));
            xSemaphoreGive(led_sem);
        }
        count++;
        if (count == 65535)
        {
            // reset counter to continue running
            count = 15;
        }
    }

}

void app_main() 
{
    // Initalize semaphores
    mpu_sem = xSemaphoreCreateBinary();
    led_sem = xSemaphoreCreateBinary();
    // create message queue to send angle data to be rendered
    angleQueue = xQueueCreate(QUEUE_SIZE, sizeof(mpu_msg_t));
    eventQueue = xQueueCreate(QUEUE_SIZE, sizeof(gesture_event_t));
    // create mpu task
    BLEInit();
    ESP_LOGI(TAG, "Started BLE task on core 1");
    xTaskCreatePinnedToCore(
        MpuTask,     // Task function
        "MpuTask",       // Task name
        4096,          // Stack size in bytes
        NULL,          // Parameters
        configMAX_PRIORITIES - 2,             // Priority
        &mpu_task_hdl,  // Task handle
        1              // Core ID (0 or 1)
    );

    ESP_LOGI(TAG, "Started MPU task on core 1");
    // create LED task
    xTaskCreatePinnedToCore(
        LedTask,     // Task function
        "LedTask",       // Task name
        4096,          // Stack size in bytes
        NULL,          // Parameters
        configMAX_PRIORITIES - 3,             // Priority
        &led_task_hdl,  // Task handle
        1              // Core ID (0 or 1)
    ); 
    ESP_LOGI(TAG, "Started Light task on core 1");

    // make scheduler class for releasing other tasks
    ESP_LOGI(TAG, "Initalize scheduler");
    xTaskCreatePinnedToCore(
        SchedTask,     // Task function
        "scheduler",       // Task name
        2048,          // Stack size in bytes
        NULL,          // Parameters
        configMAX_PRIORITIES - 1,             // Priority
        &sched_task_hdl,  // Task handle
        1              // Core ID (0 or 1)
    );
}