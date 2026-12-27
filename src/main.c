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

#define SCHED_INTV 10 // wake every 5ms for 200 hz
#define LED_REF 2 // release every 10 ms for 100 hz
#define MPU_REF 2 // release every 20 ms for 50 hz
#define PKT_SIZE 4
#define PATTERN_COUNT 8

#define IMU_STREAM 0
#define LED_ENABLE 1
#define GEST_ENABLE 1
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

static imu_sample_t batch[PKT_SIZE];

QueueHandle_t angleQueue, eventQueue;

int64_t TimeUs(struct timeval *tv_now)
{
    return (int64_t)tv_now->tv_sec * 1000000L + (int64_t)tv_now->tv_usec;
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
    // build patterns
    pattern_t *full = BuildFullPattern();
    pattern_t *fire = BuildFire();
    pattern_t *soft = BuildSoft();
    pattern_t *rotate = BuildRotate();
    pattern_t *snow = BuildSnowGlobe();
    pattern_t *sparkle = BuildSparkle();
    pattern_t *solar = BuildSolarCycle();
    pattern_t *log_pose = BuildLogPose();
    if (fire == NULL || full == NULL || soft == NULL || rotate == NULL || snow == NULL || sparkle == NULL || solar == NULL || log_pose == NULL)
    {
        while(true)
        {
            ESP_LOGI(TAG,"Failed to build all patterns");
            vTaskDelay(pdTICKS_TO_MS(1000));
        }
    }
    pattern_t *patt_arr[PATTERN_COUNT] = {solar, log_pose, sparkle, snow, rotate, full, fire, soft};
    uint8_t pat_idx = 0;
    // initalize state tracking
    led_state_t led_state = {TWIST_COLOR, false, GetPalette(0), NULL, 0, 0, 0.15, 5000000, 
                                esp_timer_get_time(), patt_arr[pat_idx]};
    /*Palette Selection*/
    //const RGB (*pal)[PAL_SIZE(PARTY)] = &PARTY;
    /*----------------*/
    float divSize = 360.0/(led_state.palette.size);
    gesture_engine_t eng_data ={0};
    gesture_pos_tracker_t data = {0};
    gesture_event_t gest;
    size_t pal_count = PaletteCount();
    float phase = 0;
    const RGB *startClr;
    const RGB *targClr;
    RGB clrTarget = {255, 0, 0};
    //led_map_t lmap = {NULL, 0};
    //float brightness = 0.25;
    Flash flash = {esp_timer_get_time(), 500000, false, &clr_flash};
    int16_t cycle_counter = 0;
    //int64_t start_us, end_us;
    while (true)
     {
        xSemaphoreTake(led_sem, portMAX_DELAY);
        //start_us = esp_timer_get_time();
        //base layer
        if (xQueueReceive(angleQueue, &eng_data, 0) == pdPASS && LED_ENABLE)
        {
            data = *eng_data.tpos;
            if (!led_state.locked && GEST_ENABLE)
            {
                switch (led_state.twist_mode)
                {
                case TWIST_COLOR:
                    switch (led_state.pat->name)
                    {
                    case PNAME_SPARKLE:
                    case PNAME_FULL:
                        led_state.clr = (int)(data.pos/divSize);
                        phase = (data.pos / divSize) - led_state.clr;
                        //ESP_LOGI(TAG,"MPU Data Received - Sel: %d, Phase: %.2f, div size: %.2f", led_state.clr, phase, divSize);
                        startClr = &(led_state.palette.pal)[led_state.clr];
                        if (led_state.clr >= led_state.palette.size - 1)
                        {
                            targClr = &(led_state.palette.pal)[0];
                        }
                        else
                        {
                            targClr = &(led_state.palette.pal)[led_state.clr + 1];
                        }
                        clrTarget = lerp(startClr, targClr, phase);
                        break;
                    case PNAME_SOFT:
                        led_state.clr = (int)(data.pos/((soft_param_t *)led_state.pat->params)->divsize);
                        phase = (data.pos / ((soft_param_t *)led_state.pat->params)->divsize) - led_state.clr;
                        startClr = &(((soft_param_t *)led_state.pat->params)->pal.pal[led_state.clr]);
                        if (led_state.clr >= ((soft_param_t *)led_state.pat->params)->pal.size - 1)
                        {
                            targClr = &(((soft_param_t *)led_state.pat->params)->pal.pal[0]);
                        }
                        else
                        {
                            targClr =  &(((soft_param_t *)led_state.pat->params)->pal.pal[led_state.clr + 1]);
                        }
                        clrTarget = lerp(startClr, targClr, phase);
                    default:
                        //TODO
                        break;
                    }
                    break;
                case TWIST_BRIGHTNESS:
                    led_state.brightness += data.rot.angle/720.0f;
                    if (led_state.brightness > 0.5)
                    {
                        led_state.brightness = 0.5;
                    }
                    else if (led_state.brightness < 0.0)
                    {
                        led_state.brightness = 0.0;
                    }
                    break;
                case TWIST_TEMPO:
                    switch (led_state.pat->name)
                    {
                        case PNAME_FIRE:
                            ((fire_param_t *)led_state.pat->params)->period += (int16_t)data.rot.angle;
                            if (((fire_param_t *)led_state.pat->params)->period > 10000)
                            {
                                ((fire_param_t *)led_state.pat->params)->period = 10000;
                            }
                            else if (((fire_param_t *)led_state.pat->params)->period < 50)
                            {
                                ((fire_param_t *)led_state.pat->params)->period = 50;
                            }
                            break;
                        case PNAME_ROTATE:
                            ((rotate_param_t *)led_state.pat->params)->period += (int16_t)data.rot.angle;
                            if (((rotate_param_t *)led_state.pat->params)->period > 500)
                            {
                                ((rotate_param_t *)led_state.pat->params)->period = 500;
                            }
                            else if (((rotate_param_t *)led_state.pat->params)->period < 5)
                            {
                                ((rotate_param_t *)led_state.pat->params)->period = 5;
                            }
                            break;
                        case PNAME_SPARKLE:
                            ((sparkle_param_t *)led_state.pat->params)->density += (float)data.rot.angle/1000.0f;
                            if (((sparkle_param_t *)led_state.pat->params)->density > 1.0)
                            {
                                ((sparkle_param_t *)led_state.pat->params)->density = 1.0;
                            }
                            else if (((sparkle_param_t *)led_state.pat->params)->density < 0.001)
                            {
                                ((sparkle_param_t *)led_state.pat->params)->density = 0.001;
                            }
                            break;
                        case PNAME_SNOW_GLOBE:
                            ((snow_param_t *)led_state.pat->params)->density += (float)data.rot.angle/1000.0f;
                            if (((snow_param_t *)led_state.pat->params)->density > 1.0)
                            {
                                ((snow_param_t *)led_state.pat->params)->density = 1.0;
                            }
                            else if (((snow_param_t *)led_state.pat->params)->density < 0.001)
                            {
                                ((snow_param_t *)led_state.pat->params)->density = 0.001;
                            }
                            break;
                        case PNAME_SOLAR:
                            ((solar_param_t *)led_state.pat->params)->period += (int16_t)data.rot.angle;
                            if (((solar_param_t *)led_state.pat->params)->period > 5000)
                            {
                                ((solar_param_t *)led_state.pat->params)->period = 5000;
                            }
                            else if (((solar_param_t *)led_state.pat->params)->period < 8)
                            {
                                ((solar_param_t *)led_state.pat->params)->period = 8;
                            }
                            break;
                        case PNAME_LOG_POSE:
                            // one full turn is 10 minutes. Ignore gyro bias at rest
                            if (fabsf(data.rot.w) > 5.0f)
                            {
                                LogPoseAdjustVoyage((log_pose_param_t *)led_state.pat->params, data.rot.angle*(600.0f/360.0f));
                            }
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
                case TWIST_PALLETE: // TODO decide to remove or limit palette based on pattern
                    switch(led_state.pat->name)
                    {
                    case PNAME_SPARKLE:
                    case PNAME_ROTATE:
                    case PNAME_FULL:
                        led_state.pal_idx = (int)(data.pos/(360.0/(float)pal_count));
                        led_state.palette = GetPalette(led_state.pal_idx);
                        divSize = 360.0/(led_state.palette.size);
                        //ESP_LOGI(TAG,"Selected Palette Index: %d, Palette Size: %d, Div Size: %.2f", led_state.pal_idx, led_state.palette.size, divSize);
                        break;
                    case PNAME_SOFT:
                        led_state.pal_idx = (int)(data.pos/(360.0/2.0f));
                        ((soft_param_t *)led_state.pat->params)->pal = GetPalette(64 + led_state.pal_idx);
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
        // effect layer
        if (xQueueReceive(eventQueue, &gest, 0) == pdPASS && GEST_ENABLE)
        {
            if (gest == GESTURE_SINGLE_TAP)
            {
                
                flash.t0 = esp_timer_get_time();
                flash.active = true;
                ESP_LOGI("EFFECT LAYER", "STARTING FLASH");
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
            else if (gest == GESTURE_DOUBLE_TAP)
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
                    flash.t0 = esp_timer_get_time();
                    flash.active = true;
                    flash.clr = &clr_flash;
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
                    flash.t0 = esp_timer_get_time();
                    flash.active = true;
                    flash.clr = &brt_flash;
                    break;
                case TWIST_TEMPO:
                    led_state.twist_mode = TWIST_PALLETE;
                    flash.t0 = esp_timer_get_time();
                    flash.active = true;
                    flash.clr = &tmp_flash;
                    break;                   
                case TWIST_PALLETE:
                    led_state.twist_mode = TWIST_COLOR;
                    flash.t0 = esp_timer_get_time();
                    flash.active = true;
                    flash.clr = &pal_flash;
                    break;
                default:
                    ESP_LOGI("LED","Working on it");
                    break;
                };
                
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
                }
            }
        }
        // composite layer
        float k = 0;
        if (flash.active)
        {
            float t = (esp_timer_get_time() - flash.t0) / (float)flash.dur_ms;
            if (t >= 1)
            {
                flash.active = false;
                ESP_LOGI("COMPOSITE LAYER", "FLASH COMPLETE");
            }
            else
            {
                k = expf(-5*t);
            }
        }
        // TODO - Clean this up. Basically either display palette one after the other or all pixels are the same color. Would be cool to find a way to switch between. Currently only palette selection mode displays like this regardless of pattern
        if (led_state.twist_mode == TWIST_PALLETE)
        {         
            uint8_t cdx = 0;
            RGB tmp;
            for(uint8_t idx = 0; idx < MAX_LED; idx++)
            {
                switch (led_state.pat->name)
                {
                case PNAME_SOFT:
                    tmp = ((soft_param_t *)led_state.pat->params)->pal.pal[cdx++];
                    if (cdx == ((soft_param_t *)led_state.pat->params)->pal.size)
                    {
                        cdx = 0;
                    }
                    break;
                default:
                    tmp = led_state.palette.pal[cdx++];
                    if (cdx == led_state.palette.size)
                    {
                        cdx = 0;
                    }
                    break;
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
            if (led_state.pat->pat_type == PATTERN_DYNAMIC) 
            {
                if (led_state.pat->name == PNAME_ROTATE)
                {
                    rotate_param_t *params = (rotate_param_t *)led_state.pat->params;
                    uint8_t pdx = params->phase;
                    for (uint8_t idx = 0; idx < 8; idx++)
                    {
                        uint8_t tdx = pdx + idx;
                        uint8_t ndx = tdx + 1;
                        if (tdx >= led_state.palette.size)
                        {
                            tdx = tdx % led_state.palette.size;
                        }
                        if (ndx >= led_state.palette.size)
                        {
                            ndx = ndx % led_state.palette.size ;
                        }
                        RGB bclr = led_state.palette.pal[tdx];
                        RGB nclr = led_state.palette.pal[ndx];
                        //ESP_LOGI("ROTATE","Pahse: %d tdx: %d ndx: %d idx: %d period: %d" , pdx, tdx, ndx, idx, params->period);
                        RGB oclr = lerp(&bclr, &nclr, (1 - cos((cycle_counter*3.14)/params->period))/2);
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
                gesture_frame_t *frame = eng_data.current_frame;
                if(eng_data.current_frame != NULL)
                {
                    if(fabsf(frame->amag) <= 1.1)
                    {
                        if (led_state.pat->name == PNAME_FIRE)
                        {
                            ResetLED(strip);
                            fire_param_t *params = (fire_param_t *)led_state.pat->params;
                            float dist;
                            RGB fclr;
                            float upper_thresh = params->upper + params->mag*sin((2*3.14)*(cycle_counter)/params->period);
                            float mid_thresh = params->mid + params->mag*sin((2*3.14)*(cycle_counter)/params->period);
                            // batch calculate distance from apex
                            for (uint8_t ldx = 0; ldx < MAX_LED; ldx++)
                            {
                                dist = calc_grav_distance(frame->acce[0], frame->acce[1], frame->acce[2], ldx);
                                if (dist <= upper_thresh)
                                {
                                    fclr = roll_random_float(params->crackle) ? RGBlend(params->uc, params->cc, esp_random() % 100) : params->uc;
                                    fclr = ScaleBrightness(&fclr, led_state.brightness);
                                }
                                else if (dist <= mid_thresh && dist > upper_thresh)
                                {
                                    fclr = params->mc;
                                    fclr = ScaleBrightness(&fclr, led_state.brightness);
                                }
                                else
                                {     
                                    fclr = params->lc;
                                    fclr = ScaleBrightness(&fclr, led_state.brightness);
                                }
                                //if flash active
                                if (flash.active)
                                {
                                    fclr = RGBlend(fclr, *flash.clr, k*255);
                                }
                                led_strip_set_pixel(strip, ldx, fclr.r, fclr.g, fclr.b);
                                cycle_counter++;
                                if (cycle_counter == params->period)
                                {
                                    cycle_counter = 0;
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
                    gesture_frame_t *frame = eng_data.current_frame;
                    snow_param_t *params = (snow_param_t *)led_state.pat->params;
                    if(eng_data.current_frame != NULL)
                    {
                        // calculate movement energy
                        float drive = fmaxf(0, (frame->gmag - 15.0f) / 200.0f) + fmaxf(0, (frame->jmag - 0.05f) / 0.08f);
                        drive = fminf(drive, 1.0f);
                        params->energy = fminf(params->energy + drive * frame->dt / 0.4f, 1.0f);
                        params->energy *= expf(-frame->dt / 2.0f);
                        // render the scene
                        float chance = params->density * params->energy * params->energy;
                        for (uint8_t idx = 0; idx < MAX_LED; idx++)
                        {
                            params->spark[idx] *= params->fade;
                            if (roll_random_float(chance))
                            {
                                params->spark[idx] = 0.4f + 0.6f *(esp_random() % 100) / 100.0f;
                            }
                            RGB c = lerp(&params->base, &params->flake, params->spark[idx]);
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
                else if (led_state.pat->name == PNAME_SPARKLE)
                {
                    sparkle_param_t *params = (sparkle_param_t *)led_state.pat->params;
                    //ESP_LOGI("Sparkle", "Iterating through leds");
                    for (uint8_t idx = 0; idx < MAX_LED; idx++)
                    {
                        params->spark[idx] *= params->fade;
                        if (roll_random_float(params->density))
                        {
                            params->spark[idx] = (esp_random() % 100) / 100.0f;
                        }
                        RGB c = lerp(&params->base, &clrTarget, params->spark[idx]);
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
                    gesture_frame_t *frame = eng_data.current_frame;
                    if (frame != NULL)
                    {
                        LogPoseUpdate((log_pose_param_t *)led_state.pat->params, frame->acce, frame->gyro, frame->jerk, frame->ts);
                    }
                    if (led_state.pat->name == PNAME_LOG_POSE && params->ready)
                    {
                        RGB frame_clr[MAX_LED];
                        ESP_LOGI("LogPose", "Rendering frame");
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
            else if (led_state.pat->pat_type == PATTERN_TIME)
            {
                if(led_state.pat->name == PNAME_SOLAR)
                {
                    gesture_frame_t *frame = eng_data.current_frame;
                    solar_param_t *params = (solar_param_t *)led_state.pat->params;
                    
                    if (frame != NULL) // use gravity to determine apex
                    {
                        ResetLED(strip);
                        uint8_t apex;
                        float dist = 9999.9f;
                        // calculate apex led based on gravity
                        for (uint8_t idx = 0; idx < MAX_LED; idx++)
                        {
                            float newdist;
                            if(led_state.locked)
                            {
                                newdist = calc_grav_distance(params->up.x, params->up.y, params->up.z, idx);
                            }
                            else
                            {
                                newdist = calc_grav_distance(frame->g[0], frame->g[1], frame->g[2], idx);
                            }
                            
                            if(newdist < dist)
                            {
                                dist = newdist;
                                apex = idx;
                            }
                        }
                        // calculate sun position based on phase and period
                        float a = (2*3.14)*((float)params->phase/(float)params->period);
                        if (!led_state.locked)
                        {
                            params->up = (vec3){LED_GRAVITY[apex][0], LED_GRAVITY[apex][1], LED_GRAVITY[apex][2]};
                        }
                        vec3 v = {-params->up.y, params->up.x, 0};
                        //rodrigues
                        vec3 pos = rotate_vec3(params->up, v, a);
                        // calculate position of each led and determine if there are above of bellow the horizion
                        uint8_t ldx = calc_closest(pos);
                        uint8_t mdx = calc_closest((vec3){-pos.x, -pos.y, -pos.z});
                        float angle_deg = calc_grav_angle_deg(pos, apex); // position angle relative to sun position
                        //ESP_LOGI("Solar","Pos - x: %.5f y:%.5f z:%.5f Phase: %d Period: %d a: %.5f Closest: %d Angle: %.5f", pos.x, pos.y, pos.z, params->phase, params->period, a, ldx, angle_deg);
                        // calculate each led angle relative to the sun position
                        RGB c;
                        // render background color
                        if (angle_deg < params->sunset_angle_low)
                        {
                            //day time
                            c = params->day;
                        }
                        else if (angle_deg > params->sunset_angle_high)
                        {
                            //night time
                            c = params->night;
                        }
                        else
                        {
                            if (angle_deg < 90.0)
                            {
                                c = lerp(&params->day, &params->sunset, (angle_deg - params->sunset_angle_low)/(90.0 - params->sunset_angle_low));
                            }
                            else
                            {
                                float p = (params->sunset_angle_high - angle_deg)/(params->sunset_angle_high - 90.0);
                                c = lerp(&params->night, &params->sunset, p);
                                ESP_LOGI("Solar", "Sunset Phase %.2f Angle: %.2f", p, angle_deg);  
                            }
                        }
                        // set led colors
                        for (uint8_t idx = 0; idx < MAX_LED; idx++)
                        {
                            RGB cs;
                            // check if rendering sun or mood
                            if (angle_deg > params->sunset_angle_high)
                            {
                                //rendering moon
                                if (idx == mdx)
                                {
                                    cs = ScaleBrightness(&params->moon, led_state.brightness);
                                }
                                else
                                {
                                    cs = ScaleBrightness(&c, led_state.brightness);
                                }
                            }
                            else if (angle_deg < params->sunset_angle_low)
                            {
                                if(idx == ldx)
                                {
                                    cs = ScaleBrightness(&params->sun, led_state.brightness);
                                }
                                else
                                {
                                    cs = ScaleBrightness(&c, led_state.brightness);
                                }
                            }
                            else
                            {
                                // inbetween so render both
                                if (idx == ldx)
                                {
                                    if (angle_deg < 90.0)
                                    {
                                        // transition sun to sunset color
                                        RGB csun = lerp(&params->sun, &params->sunset, (angle_deg - params->sunset_angle_low)/(90.0 - params->sunset_angle_low));
                                        cs = ScaleBrightness(&csun, led_state.brightness);
                                    }
                                    else
                                    {
                                        cs = ScaleBrightness(&c, led_state.brightness);
                                    }
                                }
                                else if (idx == mdx)
                                {
                                    if (angle_deg > 90.0)
                                    {
                                        // transition sun to sunset color
                                        RGB cmoon = lerp(&params->moon, &params->sunset, (params->sunset_angle_high - angle_deg)/(params->sunset_angle_high - 90.0));
                                        cs = ScaleBrightness(&cmoon, led_state.brightness);
                                    }
                                    else
                                    {
                                        cs = ScaleBrightness(&c, led_state.brightness);
                                    }
                                }
                                else
                                {
                                    cs = ScaleBrightness(&c, led_state.brightness);
                                }
                            }
                            if (flash.active)
                            {
                                cs = RGBlend(cs, *flash.clr, k*255);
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
            }
            else // PATTERN_STATIC
            {
                if (led_state.pat->name == PNAME_FULL || led_state.pat->name == PNAME_SOFT)
                {
                    //blend
                    RGB clrOutput = clrTarget;
                    if (flash.active)
                    {
                        clrOutput = RGBlend(clrTarget, *flash.clr, k*255);
                    }
                    //scale color
                    clrOutput = ScaleBrightness(&clrOutput, led_state.brightness);
                    scene_t temp_scene = led_state.pat->pat[led_state.pat->pdx];
                    //ESP_LOGI("PATTERN","Pattern step: %d of %d",led_state.pat->pdx, led_state.pat->pmax );
                    for(uint8_t idx = 0; idx < temp_scene.size; idx++)
                    { 
                        led_strip_set_pixel(strip, temp_scene.active[idx], clrOutput.r, clrOutput.g, clrOutput.b);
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
        }
        led_strip_refresh(strip);
        //end_us = esp_timer_get_time() - start_us;
        //ESP_LOGI("LED", "Completed in %lld us", end_us);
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
    mpu6050_raw_acce_value_t racce;
    mpu6050_raw_gyro_value_t rgyro;
    int64_t rStart_us;
    uint8_t counter = 0;
    // initialize gesture engine
    gesture_engine_t eng = {NULL, GESTURE_NONE, NULL, NULL, NULL};
    char buff[20];
    if(init_gesture_engine(&eng) != GESTURE_OK)
    {
        while(true)
        {
            ESP_LOGI(TAG,"FAILED TO INITALIZE GESTURE ENGINE");
            vTaskDelay(pdTICKS_TO_MS(1000));
        }
    }
    ESP_LOGI(TAG,"INITALIZED GESTURE ENGINE");
    while(true)
    { 
        xSemaphoreTake(mpu_sem, portMAX_DELAY);
        // Read from device 1
        rStart_us = esp_timer_get_time();
        mpu6050_get_acce_and_raw(mpu6050, &acce, &racce);
        mpu6050_get_gyro_and_raw(mpu6050, &gyro, &rgyro);
        mpu6050_get_temp(mpu6050, &temp);
        // proccess data
        update_engine(&eng, &acce, &gyro, esp_timer_get_time());
        // Send copy of current position struct
        if (xQueueSend(angleQueue, &eng, pdMS_TO_TICKS(10)) != pdPASS)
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
        if (IMU_STREAM) // for debug. Transmitt BLE packet to a client
        {
            //asemble payload
            imu_sample_t temp = {rStart_us,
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
            gettimeofday(&tv_now, NULL);
            //ESP_LOGI("Scheduler","Sched Count: %d Releasing MPU Task at: %lld", count, TimeUs(&tv_now));
            xSemaphoreGive(mpu_sem);
        }
        if (count % (LED_REF) == 0)
        {
            //release LED task
            gettimeofday(&tv_now, NULL);
            //ESP_LOGI("Scheduler","Sched Count: %d Releasing LED Task at: %lld", count, TimeUs(&tv_now));
            xSemaphoreGive(led_sem);
        }
        count++;
        if (count == 65535)
        {
            // reset counter to continue running
            count = 15;
        }
        //vTaskDelay(pdMS_TO_TICKS(SCHED_INTV));
    }

}

void app_main() 
{
    // Initalize semaphores
    mpu_sem = xSemaphoreCreateBinary();
    led_sem = xSemaphoreCreateBinary();
    // create message queue to send angle data to be rendered
    angleQueue = xQueueCreate(5, sizeof(gesture_engine_t));
    eventQueue = xQueueCreate(5, sizeof(gesture_event_t));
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
        configMAX_PRIORITIES - 1,             // Priority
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
        configMAX_PRIORITIES - 3,             // Priority
        &sched_task_hdl,  // Task handle
        1              // Core ID (0 or 1)
    );
}