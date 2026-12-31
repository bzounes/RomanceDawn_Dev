//
// host.c
// Runs the real LedTask() from src/main.c on a computer. LedTask() blocks on its
// semaphore once per frame, and the simulator lives inside that call: it moves
// the clock forward, feeds the gesture engine and lets the frame render.
//
// usage: host motion.txt frames.bin seed shakes log
//   motion.txt  one IMU sample per line: time_us ax ay az gx gy gz
//   frames.bin  per frame: int64 time_us, then MAX_LED * RGB
//   shakes      shake events sent before the start, selects the pattern
//
#include "../src/main.c"

bool sim_log = false;

static FILE *motion, *frames;
static int64_t now_us = 1000000; // LedTask starts one second after boot
static int64_t start_us;
static int shakes;
static bool recording = false;
static uint32_t rng;
static uint8_t pixels[MAX_LED][3];
static gesture_engine_t engine;

// the next IMU sample waiting to be delivered
static struct { bool valid; int64_t t; mpu6050_acce_value_t a; mpu6050_gyro_value_t g; } next;

static void fail(const char *msg)
{
    fprintf(stderr, "host: %s\n", msg);
    exit(1);
}

static void read_sample(void)
{
    next.valid = fscanf(motion, "%" SCNd64 " %f %f %f %f %f %f", &next.t,
                        &next.a.acce_x, &next.a.acce_y, &next.a.acce_z,
                        &next.g.gyro_x, &next.g.gyro_y, &next.g.gyro_z) == 7;
}

// one pass of the MpuTask() loop. The tap detector reads the clock itself, so the clock
// has to show the time of the sample and not the time of the LED frame that follows
static void deliver_sample(void)
{
    int64_t frame_us = now_us;
    now_us = start_us + next.t;
    update_engine(&engine, &next.a, &next.g, start_us + next.t);
    if (engine.gest >= GESTURE_SINGLE_TAP)
    {
        char name[20];
        DecodeGesture(engine.gest, name, sizeof(name));
        printf("%" PRId64 " %s\n", next.t, name);
    }
    mpu_msg_t msg = {*engine.tpos, *engine.current_frame};
    xQueueSend(angleQueue, &msg, 0);
    xQueueSend(eventQueue, &engine.gest, 0);
    now_us = frame_us;
    read_sample();
}

int main(int argc, char **argv)
{
    if (argc != 6)
    {
        fail("expected: motion.txt frames.bin seed shakes log");
    }
    motion = fopen(argv[1], "r");
    frames = fopen(argv[2], "wb");
    rng = (uint32_t)strtoul(argv[3], NULL, 10) * 2654435761u + 1;
    shakes = atoi(argv[4]);
    sim_log = atoi(argv[5]) != 0;
    if (motion == NULL || frames == NULL)
    {
        fail("cannot open files");
    }
    if (rng == 0)
    {
        rng = 1;
    }
    angleQueue = xQueueCreate(QUEUE_SIZE, sizeof(mpu_msg_t));
    eventQueue = xQueueCreate(QUEUE_SIZE, sizeof(gesture_event_t));
    if (init_gesture_engine(&engine) != GESTURE_OK)
    {
        fail("gesture engine failed to start");
    }
    read_sample();
    LedTask(NULL); // leaves through exit() when the motion ends
    return 0;
}

// --- the frame loop ---
BaseType_t xSemaphoreTake(SemaphoreHandle_t sem, TickType_t wait)
{
    now_us += SCHED_INTV * LED_REF * 1000;
    if (shakes > 0)
    {
        gesture_event_t shake = GESTURE_SHAKE;
        xQueueSend(eventQueue, &shake, 0);
        shakes--;
        return pdTRUE;
    }
    if (!recording)
    {
        recording = true;
        start_us = now_us;
    }
    if (!next.valid)
    {
        if (fclose(frames) != 0)
        {
            fail("cannot write frames");
        }
        exit(0);
    }
    while (next.valid && start_us + next.t <= now_us)
    {
        deliver_sample();
    }
    return pdTRUE;
}

esp_err_t led_strip_set_pixel(led_strip_handle_t s, uint32_t idx, uint32_t r, uint32_t g, uint32_t b)
{
    if (idx >= MAX_LED)
    {
        fprintf(stderr, "host: led_strip_set_pixel index %u is out of range\n", (unsigned)idx);
        return ESP_FAIL;
    }
    pixels[idx][0] = (uint8_t)r;
    pixels[idx][1] = (uint8_t)g;
    pixels[idx][2] = (uint8_t)b;
    return ESP_OK;
}

esp_err_t led_strip_refresh(led_strip_handle_t s)
{
    if (recording)
    {
        int64_t t = now_us - start_us;
        fwrite(&t, sizeof(t), 1, frames);
        fwrite(pixels, sizeof(pixels), 1, frames);
    }
    return ESP_OK;
}

esp_err_t led_strip_clear(led_strip_handle_t s)
{
    memset(pixels, 0, sizeof(pixels));
    return led_strip_refresh(s);
}

esp_err_t led_strip_new_rmt_device(const led_strip_config_t *c, const led_strip_rmt_config_t *r, led_strip_handle_t *out)
{
    *out = pixels;
    return ESP_OK;
}

// --- clock and random ---
int64_t esp_timer_get_time(void) { return now_us; }

uint32_t esp_random(void) // xorshift32, repeatable for a given seed
{
    rng ^= rng << 13;
    rng ^= rng >> 17;
    rng ^= rng << 5;
    return rng;
}

// --- queues ---
struct sim_queue { unsigned len, size, head, count; uint8_t *buf; };

QueueHandle_t xQueueCreate(unsigned len, unsigned item_size)
{
    QueueHandle_t q = calloc(1, sizeof(*q));
    q->len = len;
    q->size = item_size;
    q->buf = calloc(len, item_size);
    return q;
}

BaseType_t xQueueSend(QueueHandle_t q, const void *item, TickType_t wait)
{
    if (q->count == q->len)
    {
        return pdFAIL;
    }
    memcpy(q->buf + ((q->head + q->count++) % q->len) * q->size, item, q->size);
    return pdPASS;
}

BaseType_t xQueueReceive(QueueHandle_t q, void *item, TickType_t wait)
{
    if (q->count == 0)
    {
        return pdFAIL;
    }
    memcpy(item, q->buf + q->head * q->size, q->size);
    q->head = (q->head + 1) % q->len;
    q->count--;
    return pdPASS;
}

// LedTask() only delays when it is stuck, e.g. after a pattern failed to build
void vTaskDelay(TickType_t ticks) { fail("LedTask is stuck in a delay, run with --log to see why"); }

// --- referenced by code that is compiled but never run here (MpuTask, BLE, app_main) ---
uint16_t imu_val_handle;
int16_t conn;
volatile bool subscribed;
BaseType_t xTaskCreatePinnedToCore(void (*fn)(void *), const char *name, uint32_t stack, void *arg,
                                   unsigned prio, TaskHandle_t *hdl, int core) { return pdPASS; }
SemaphoreHandle_t xSemaphoreCreateBinary(void) { return NULL; }
BaseType_t xSemaphoreGive(SemaphoreHandle_t sem) { return pdTRUE; }
void BLEInit(void) {}
int ble_att_mtu(uint16_t c) { return 0; }
struct os_mbuf *ble_hs_mbuf_from_flat(const void *data, uint16_t len) { return NULL; }
int ble_gatts_notify_custom(uint16_t c, uint16_t handle, struct os_mbuf *om) { return 0; }
void vTaskDelete(TaskHandle_t task) {}
TaskHandle_t xTaskGetIdleTaskHandleForCore(BaseType_t core) { return NULL; }
void vTaskGetInfo(TaskHandle_t task, TaskStatus_t *status, BaseType_t stack, eTaskState state) { *status = (TaskStatus_t){0}; }
esp_err_t i2c_master_init(i2c_master_bus_handle_t *bus) { return ESP_OK; }
esp_err_t i2c_dev_init(i2c_master_bus_handle_t *bus, i2c_master_dev_handle_t *dev, uint16_t addr) { return ESP_OK; }
esp_err_t i2c_master_bus_reset(i2c_master_bus_handle_t bus) { return ESP_OK; }
esp_err_t i2c_sensor_mpu6050_config(mpu6050_handle_t mpu) { return ESP_OK; }
mpu6050_handle_t mpu6050_create(i2c_master_dev_handle_t *port, uint16_t addr) { return NULL; }
esp_err_t mpu6050_get_acce_and_raw(mpu6050_handle_t s, mpu6050_acce_value_t *const a, mpu6050_raw_acce_value_t *const r) { return ESP_OK; }
esp_err_t mpu6050_get_gyro_and_raw(mpu6050_handle_t s, mpu6050_gyro_value_t *const g, mpu6050_raw_gyro_value_t *const r) { return ESP_OK; }
