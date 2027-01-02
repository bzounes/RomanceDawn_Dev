//
// main.c
// Brenden Zounes
// 12/3/2026
// RomanceDawn main file. This is a software for an interactive smart light 
// device that uses accelerometer data to interpret gestutres (shake, twists, 
// and taps) as the primary method of interfacing with the device. Single 
// tapping toggles a lock state. Double tapping toggles the configuration mode
// which, depending on the active pattern, adjusts the color, brightness, tempo,
// and palette of the active pattern. Shaking the device changes the pattern.
// twisting acts as a way to adjust the color, brightness, tempo, or palette
// depending of the configuration mode. Only horizontal twist (yaw) changes the
// settings and works in any orrientation. FreeRTOS is leveraged to coordinate 
// 3 tasks: scheduler, MPU, and LED. The scheduler task runs at 200 Hz and 
// releases a semaphore when appropriate for the MPU or LED task. The MPU task
// runs at 200 Hzs and uses an MPU6050 library to read sensor data and process 
// the data to interpret if a gesture has occured. The LED task runs at 66.7 Hz
// and manages the internal pattern state machine and rendering the LEDs. This
// software was developed on an ESP32 devkit with an MPU6050 module and WS2812
// LED strip. The native ESP-IDF led_strip library is used for the LED control.
// This main file contains configurations for enabling BLE streaming of 
// accelerometer data and outputing timing / load metrics to a serial port. The
// LED rendering and gesture reactions can be enabled from this file as well.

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
#include <sys/time.h>
#include "gestures_engine.h"
#include <math.h>
#include "pattern.h"
#include "grav_map.h"
#include "esp_random.h"

// Sequencer parameters
#define SCHED_INTV 5 // wake every 5ms for 200 hz
#define LED_REF 3 // release every 15 ms for 66.67 hz
#define MPU_REF 1 // release every 5 ms for 200 hz
// Sensor retry parameters
#define SENSOR_MAX_ERRORS 5 // failed reads in a row before the sensor is restarted
#define SENSOR_RETRY_MS 500 // wait between restart attempts
// LED and Gesture enabling
#define LED_ENABLE 1
#define TWIST_ENABLE 1
#define TAP_ENABLE 1
#define SHAKE_ENABLE 1
// BLE compile time enable for data collection
#define IMU_STREAM 0
// Timing trace compile time enable
#define TIMING_ENABLE 0
// Size of the message queue for sending MPU data to the LED task
#define QUEUE_SIZE 5
static SemaphoreHandle_t mpu_sem, led_sem; 

const char TAG[] = "Romance_Dawn_V2";

// Flash colors for transitioning modes and locking
static RGB clr_flash = {0,0,255};
static RGB brt_flash = {255,255,255};
static RGB tmp_flash = {255,255,0};
static RGB pal_flash = {0,255,255};
static RGB lck_flash = {255,0,0};
static RGB ulk_flash = {0,255,0};

#define NIGHT_MIN_BLUE 2 //prevents the night sky from going completly black

// Compile time option to output timing metrics
#if TIMING_ENABLE
// For timing stats tracing
typedef struct { uint32_t n, max; uint64_t sum; } stat_t;
static stat_t st_mpu_start, st_mpu_done, st_led_start, st_led_done;
static volatile uint32_t mpu_rel, led_rel;   // release times, us
static volatile uint32_t mpu_miss, led_miss, q_full, read_err;
static portMUX_TYPE st_mux = portMUX_INITIALIZER_UNLOCKED;

static void StatsTask(void *arg)
{
    stat_t *src[4] = {&st_mpu_start, &st_mpu_done, &st_led_start, &st_led_done};
    const char *name[4] = {"MPU start", "MPU done", "LED start", "LED done"};
    TaskStatus_t ts;
    uint32_t idle0 = 0;
    int64_t t0 = 0;
    while (true)
    {
        vTaskDelay(pdMS_TO_TICKS(1000));
        vTaskGetInfo(xTaskGetIdleTaskHandleForCore(1), &ts, pdFALSE, eReady);
        int64_t t = esp_timer_get_time();
        uint32_t idle = (uint32_t)ts.ulRunTimeCounter - idle0;
        uint32_t mpu_max = src[1]->max;
        uint32_t led_max = src[3]->max;
        uint32_t mpu_mean = src[1]->sum/src[1]->n;
        uint32_t led_mean = src[3]->sum/src[3]->n;
        float max_util = (float)mpu_max/(float)(SCHED_INTV * MPU_REF * 1000.0) + (float)led_max/(float)(SCHED_INTV * LED_REF * 1000.0);
        float mean_util = (float)mpu_mean/(float)(SCHED_INTV * MPU_REF * 1000.0) + (float)led_mean/(float)(SCHED_INTV * LED_REF * 1000.0);
        if (t0) ESP_LOGI("STATS", "core 1 load %.1f%% max utilization %.2f%  mean utilization %.2f%", 100.0f - 100.0f * idle / (float)(t - t0), max_util * 100.0f, mean_util * 100.0f);
        idle0 = (uint32_t)ts.ulRunTimeCounter;
        t0 = t;
        for (int k = 0; k < 4; k++)
        {
            portENTER_CRITICAL(&st_mux);
            stat_t s = *src[k];
            *src[k] = (stat_t){0};
            portEXIT_CRITICAL(&st_mux);
            ESP_LOGI("STATS", "%s n=%lu mean=%lu max=%lu", name[k], (unsigned long)s.n,
                     (unsigned long)(s.n ? s.sum / s.n : 0), (unsigned long)s.max);
        }
        ESP_LOGI("STATS", "miss mpu=%lu led=%lu qfull=%lu readerr=%lu", (unsigned long)mpu_miss,
                 (unsigned long)led_miss, (unsigned long)q_full, (unsigned long)read_err);
    }
}

static void StatAdd(stat_t *s, uint32_t v)
{
    portENTER_CRITICAL(&st_mux);
    s->n++; s->sum += v;
    if (v > s->max) s->max = v;
    portEXIT_CRITICAL(&st_mux);
}
#endif

// Configuration for BLE data streaming
#if IMU_STREAM
#include "ble.h"
#define PKT_SIZE 4
typedef struct __attribute__((__packed__)) {
    int64_t ts;
    int16_t rax, ray, raz;
    int16_t rgx, rgy, rgz;
    float ax, ay, az;
    float gx, gy, gz;
    uint8_t gest;
} imu_sample_t; //45 bytes

extern uint16_t imu_val_handle;
extern int16_t conn;
extern volatile bool subscribed;
static imu_sample_t batch[PKT_SIZE];
#endif

// Format for message queue between MPU and LED tasks
typedef struct 
{
    gesture_pos_tracker_t tpos;
    gesture_frame_t frame;
} mpu_msg_t;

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

// LED task. Manages the internal state machine for the patterns and rendering
// of the LEDs. Consumes messages from the MPU queue to respond to which gesture
// was detected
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
    gesture_frame_t steady = {.n = -1}; // latest sample that shows which way is up
    gesture_event_t gest;
    size_t pal_count = PaletteCount();
    Flash flash = {esp_timer_get_time(), 500000, false, &clr_flash};
    int16_t cycle_counter = 0;
    // for draining the queue
    bool angleReady = false;

    while (true)
     {
        xSemaphoreTake(led_sem, portMAX_DELAY);
#if TIMING_ENABLE
        uint32_t rel = led_rel;
        StatAdd(&st_led_start, (uint32_t)esp_timer_get_time() - rel);
#endif
    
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
            if (msg.frame.amag <= 1.1)
            {
                steady = msg.frame;
            }
        }
        if (data.active)
        {
            angleReady = true;
        }
        //base layer - determine base attributes of the pattern that is running
        if (angleReady)
        {
            if (!led_state.locked && data.active && TWIST_ENABLE)
            {
                switch (led_state.twist_mode)
                {
                // Adjust the display color 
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
                        break;
                    }
                    break;
                // Adjust the global brighness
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
                // Adjust the pattern tempo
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
                        case PNAME_PULSE:
                            PulseUpdateBeat((pulse_param_t *)led_state.pat->params, data.rot.angle);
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
                // Adjust the pattern palette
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
                    case PNAME_PULSE:
                        PulseUpdatePalette(led_state.palette, (pulse_param_t *)led_state.pat->params);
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

        // effect layer -- effects layered onto the base pattern
        while (xQueueReceive(eventQueue, &gest, 0) == pdTRUE && TAP_ENABLE)
        {
            if (gest == GESTURE_SINGLE_TAP && TAP_ENABLE)
            {
                if(led_state.pat->name == PNAME_LED_MAP)
                {
                    lmap_param_t *params = (lmap_param_t *)(led_state.pat->params);
                    LMapUpdatePos(params, GESTURE_SINGLE_TAP);
                }
                else
                {
                    flash.t0 = esp_timer_get_time();
                    flash.active = true;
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
            }
            // State machine managing configuration mode           
            else if (gest == GESTURE_DOUBLE_TAP && !led_state.locked && TAP_ENABLE)
            {
                if(led_state.pat->name == PNAME_LED_MAP)
                {
                    lmap_param_t *params = (lmap_param_t *)(led_state.pat->params);
                    LMapUpdatePos(params, GESTURE_DOUBLE_TAP);
                }
                else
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
                        case PNAME_PULSE:
                            led_state.twist_mode = TWIST_PALLETE;
                            break;
                        default:
                            led_state.twist_mode = TWIST_BRIGHTNESS;
                            break;
                        }
                        break;                   
                    case TWIST_PALLETE:
                        led_state.twist_mode = (led_state.pat->name == PNAME_ROTATE || led_state.pat->name == PNAME_PULSE) ? TWIST_BRIGHTNESS : TWIST_COLOR;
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
                        case PNAME_PULSE:
                            PulseUpdatePalette(led_state.palette, (pulse_param_t *)led_state.pat->params);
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
            }
            // State machine managing active pattern           
            else if (gest == GESTURE_SHAKE && SHAKE_ENABLE)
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
                    case PNAME_PULSE:
                        PulseUpdatePalette(led_state.palette, (pulse_param_t *)led_state.pat->params);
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
        if (LED_ENABLE)
        {
            // Dynamic patterns change on their own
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
                else if (led_state.pat->name == PNAME_LED_MAP)
                {
                    lmap_param_t *params = (lmap_param_t *)(led_state.pat->params);
                    RGB oclr = LMapRender(params);
                    uint8_t idx = LMapGetPos(params);
                    if (flash.active)
                    {
                        oclr = RGBlend(oclr, *flash.clr, k*255);
                    }
                    oclr = ScaleBrightness(&oclr, led_state.brightness);
                    ResetLED(strip);
                    led_strip_set_pixel(strip, idx, oclr.r, oclr.g, oclr.b);
                }
                else if (led_state.pat->name == PNAME_PULSE)
                {
                    pulse_param_t *params = (pulse_param_t *)(led_state.pat->params);
                    PulseBeat(params, ((float)(SCHED_INTV * LED_REF))/1000.0);
                    RGB oclr = PulseRenderColor(params);
                    if (flash.active)
                    {
                        oclr = RGBlend(oclr, *flash.clr, k*255);
                    }
                    oclr = ScaleBrightness(&oclr, led_state.brightness);
                    ResetLED(strip);
                    for(uint8_t idx = 0; idx < MAX_LED; idx++)
                    {
                        led_strip_set_pixel(strip, idx, oclr.r, oclr.g, oclr.b);
                    }
                }
            }
            // Gravity patterns use the gravity orientation for the pattern
            else if (led_state.pat->pat_type == PATTERN_GRAVITY)
            {
                if (led_state.pat->name == PNAME_FIRE && steady.n >= 0)
                {
                    ResetLED(strip);
                    fire_param_t *params = (fire_param_t *)led_state.pat->params;
                    float upper_thresh = params->upper + params->mag*sin((2*3.14)*(cycle_counter)/params->period);
                    float mid_thresh = params->mid + params->mag*sin((2*3.14)*(cycle_counter)/params->period);
                    // batch calculate distance from apex
                    float dist;
                    for (uint8_t ldx = 0; ldx < MAX_LED; ldx++)
                    {
                        dist = calc_grav_distance(steady.acce[0], steady.acce[1], steady.acce[2], ldx);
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
            // Procedual patterns are procedual generated based on the scene
            else if (led_state.pat->pat_type == PATTERN_PROCEDUAL)
            {
                if (led_state.pat->name == PNAME_SNOW_GLOBE)
                {
                    snow_param_t *params = (snow_param_t *)led_state.pat->params;
                    // every sample adds movement energy, but the scene is only drawn once
                    float chance = 0;
                    for (uint8_t f = 0; f < fcounter; f++)
                    {
                        chance = SnowCalcChance(params, &frames[f]);
                    }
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
                    // every sample moves the needle, but the scene is only drawn once
                    for (uint8_t f = 0; f < fcounter; f++)
                    {
                        LogPoseUpdate(params, frames[f].acce, frames[f].gyro, frames[f].jerk, frames[f].ts);
                    }
                    if (params->ready)
                    {
                        RGB frame_clr[MAX_LED];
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
            // Time patterns are rendered based on the current time
            else if (led_state.pat->pat_type == PATTERN_TIME)
            {
                if(led_state.pat->name == PNAME_SOLAR)
                {
                    solar_param_t *params = (solar_param_t *)led_state.pat->params;
                    // calculate apex led based on gravity
                    if (!led_state.locked && steady.n >= 0)
                    {
                        SolarCalcApex(params, &steady);
                    }
                    float angle_deg = SolarCalcAngle(params);
                    SolarCalcWeights(params, angle_deg);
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
                        if (angle_deg > 90.0f && cs.b < NIGHT_MIN_BLUE)
                        {
                            cs.b = NIGHT_MIN_BLUE;
                        }
                        led_strip_set_pixel(strip, idx, cs.r, cs.g, cs.b);
                    }
                    params->phase++;
                    if(params->phase > params->period)
                    {
                        params->phase = 0;
                    }
                }
            }
            // Static patterns do not change unless interacted with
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
        }
        // reset queue flags
        data = (gesture_pos_tracker_t){.active = false, .direction = false, .pos = 0.0, .update_thresh = 0.0, .rot = (gesture_rotation_t){0}};
        angleReady = false;
#if TIMING_ENABLE
        StatAdd(&st_led_done, (uint32_t)esp_timer_get_time() - rel);
#endif
    }
}

#if IMU_STREAM
int imu_notify(const void *data, uint16_t len)
{
    if (!subscribed) return BLE_HS_ENOTCONN;
    if (len > ble_att_mtu(conn) - 3) return BLE_HS_EMSGSIZE;

    struct os_mbuf *om = ble_hs_mbuf_from_flat(data, len);
    if (!om) return BLE_HS_ENOMEM;

    // consumes om on success or failure, so don't free it
    return ble_gatts_notify_custom(conn, imu_val_handle, om);
}
#endif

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

// Task for reading accelerometer data and piping it to the gesture engine. If 
// a gesture is detected, a message will be sent to a queue for the LED task to
// update.
TaskHandle_t mpu_task_hdl = NULL;
void MpuTask(void *pvParameters)
{
    i2c_master_bus_handle_t bus_handle;
    i2c_master_dev_handle_t dev_handle;
    mpu6050_handle_t mpu6050 = NULL;
    // Initalize the i2c bus and add the sensor to it
    ESP_LOGI(TAG,"Initalizing I2C");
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
    ESP_LOGI(TAG,"Starting Sensor");
    StartSensor(bus_handle, mpu6050);
    ESP_LOGI(TAG, "MPU6050 initialized");
    mpu6050_acce_value_t acce;
    mpu6050_gyro_value_t gyro;
    mpu6050_raw_acce_value_t racce;
    mpu6050_raw_gyro_value_t rgyro;
    uint8_t errors = 0;
    // BLE streaming variables
#if IMU_STREAM
    uint8_t counter = 0;
    int64_t read_start;
#endif
    // initialize gesture engine
    gesture_engine_t eng = {NULL, GESTURE_NONE, NULL, NULL, NULL, NULL, NULL};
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

#if TIMING_ENABLE
        uint32_t rel = mpu_rel;
        StatAdd(&st_mpu_start, (uint32_t)esp_timer_get_time() - rel);
#endif
#if IMU_STREAM
        read_start = esp_timer_get_time();
#endif
        ret = ReadSensor(mpu6050, &acce, &racce, &gyro, &rgyro);
        if (ret != ESP_OK)
        {          
#if TIMING_ENABLE
            read_err++;
#endif
            errors++;
            // skip this sample, and restart the sensor if it keeps failing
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
        update_engine(&eng, &acce, &gyro, esp_timer_get_time());
        // Send copy of data from pointers owned by gesture engine
        mpu_msg_t msg = {*eng.tpos, *eng.current_frame};
        if (xQueueSend(angleQueue, &msg, 0) != pdPASS)
        {
            ESP_LOGI(TAG,"Message Queue is Full!");
#if TIMING_ENABLE
            q_full++;
#endif
        }
        if (xQueueSend(eventQueue, &eng.gest, 0) != pdPASS)
        {
            ESP_LOGI(TAG,"Impulse Message Queue is Full!");
#if TIMING_ENABLE
            q_full++;
#endif
        }
#if IMU_STREAM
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
#endif
#if TIMING_ENABLE
        StatAdd(&st_mpu_done, (uint32_t)esp_timer_get_time() - rel);
#endif
    }
}

// Task for coordinating when the release the MPU and LED tasks
TaskHandle_t sched_task_hdl = NULL;
void SchedTask(void *pvParameters)
{
    //struct timeval tv_now;
    ESP_LOGI("Scheduler", "Starting scheduler");
    while(true)
    {
        // wraping functionality to continue running if max is reached
        // NOTE: Count initialization will need to change if release frequencies change
        for (uint16_t count = 0; count < UINT16_MAX; count++)
        {
            vTaskDelay(pdMS_TO_TICKS(SCHED_INTV));
            if (count % (MPU_REF) == 0) //release mpu task
            {
#if TIMING_ENABLE
                mpu_rel = (uint32_t)esp_timer_get_time();
                if (xSemaphoreGive(mpu_sem) != pdTRUE) mpu_miss++;
#else
                xSemaphoreGive(mpu_sem);
#endif 
            }
            if (count % (LED_REF) == 0) //release LED task
            {
#if TIMING_ENABLE
                led_rel = (uint32_t)esp_timer_get_time();
                if (xSemaphoreGive(led_sem) != pdTRUE) led_miss++;
#else
                xSemaphoreGive(led_sem);
#endif
            }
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
#if IMU_STREAM
    BLEInit();
    ESP_LOGI(TAG, "Started BLE task on core 1");
#endif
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
#if TIMING_ENABLE
    // For timing stats printing on core 0
    ESP_LOGI(TAG, "Initalize scheduler");
    xTaskCreatePinnedToCore(
        StatsTask,     // Task function
        "stats",       // Task name
        2048,          // Stack size in bytes
        NULL,          // Parameters
        configMAX_PRIORITIES - 1,             // Priority
        NULL,  // Task handle
        0              // Core ID (0 or 1)
    );
#endif
}