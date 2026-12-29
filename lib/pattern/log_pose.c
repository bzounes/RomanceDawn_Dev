//
// log_pose.c
// Log Pose pattern. See log_pose.h
//

#include "log_pose.h"
#include "palette.h"
#include <math.h>
#include <string.h>
#include "esp_random.h"

#define LP_PI 3.14159265f
#define DEG_TO_RAD (LP_PI / 180.0f)
#define MAX_DT 0.1f // longest step integrated, e.g. after another pattern was showing
// The clock wraps so sinf() and cosf() stay fast, they are slow for inputs above about 200.
// Every wave repeats after this time as long as its speed is a multiple of 0.1 rad/s
#define CLOCK_PERIOD (20.0f * LP_PI)

// gyro bias: learned when the reading holds steady for STILL_TIME
#define STILL_TIME 1.0f
#define STILL_BAND 1.0f // deg/s around the running average
#define BIAS_MAX 5.0f // deg/s, anything faster is a real rotation

// needle
#define NEEDLE_LIFT 0.25f // raise the needle slightly above the horizon
#define NEEDLE_FOCUS 7.0f // glow falloff, about 20 degrees wide
#define SPRING_K 25.0f
#define SPRING_C 2.0f
#define KICK_FLOOR 0.05f // g per frame, ignores sensor noise and slow turns
#define KICK_GAIN 4.0f
#define KICK_MAX 2.0f // rad/s
#define TURN_RATE 0.7f // rad/s when swinging to a new heading
#define TREMBLE 0.03f

// dawn, in seconds
#define DAWN_RISE 20.0f
#define DAWN_HOLD 15.0f
#define DAWN_SET 15.0f
#define DAWN_EDGE 0.6f // softness of the leading edge (rad)

// each stop on the voyage is a palette, displayed when dawn breaks
static const palette_t ISLANDS[] = {
    {SAKURA, PAL_SIZE(SAKURA)}, // Drum Island
    {DESERT, PAL_SIZE(DESERT)}, // Alabasta
    {GOLD, PAL_SIZE(GOLD)}, // Skypiea
    {CORAL_REEF, PAL_SIZE(CORAL_REEF)}, // Fish-Man Island
};
#define ISLAND_COUNT (sizeof(ISLANDS) / sizeof(ISLANDS[0]))

static float clampf(float x, float lo, float hi)
{
    return fminf(fmaxf(x, lo), hi);
}

static float smooth(float x)
{
    x = clampf(x, 0.0f, 1.0f);
    return x * x * (3.0f - 2.0f * x);
}

static vec3 unit(vec3 v, vec3 fallback)
{
    float m = sqrtf(dot(v, v));
    return m > 1e-4f ? mul(v, 1.0f / m) : fallback;
}

// remove the part of v that points along the unit vector n
static vec3 flatten(vec3 v, vec3 n)
{
    return add(v, mul(n, -dot(v, n)));
}

static vec3 any_perpendicular(vec3 n)
{
    vec3 ref = fabsf(n.x) < 0.7f ? (vec3){1, 0, 0} : (vec3){0, 1, 0};
    return unit(flatten(ref, n), ref);
}


static float random_unit(void)
{
    return (float)esp_random() / (float)UINT32_MAX;
}

void LogPoseInit(log_pose_param_t *p)
{
    memset(p, 0, sizeof(*p));
    p->abyss = (RGB){0, 7, 45};
    p->crest = (RGB){0, 34, 72};
    p->sky = (RGB){0, 0, 10};
    p->lamp = (RGB){255, 130, 30};
    p->voyage = LOG_POSE_VOYAGE_DEFAULT;
    p->dawn = -1.0f;
    for (uint8_t idx = 0; idx < MAX_LED; idx++)
    {
        vec3 v = {LED_GRAVITY[idx][0], LED_GRAVITY[idx][1], LED_GRAVITY[idx][2]};
        p->led[idx] = unit(v, (vec3){0, 0, 1});
    }
}

void LogPoseAdjustVoyage(log_pose_param_t *p, float seconds)
{
    p->voyage = clampf(p->voyage + seconds, LOG_POSE_VOYAGE_MIN, LOG_POSE_VOYAGE_MAX);
}

// returns the rotation rate in rad/s with the bias removed
static vec3 correct_gyro(log_pose_param_t *p, vec3 raw, float dt)
{
    vec3 diff = add(raw, mul(p->gyro_avg, -1.0f));
    p->gyro_avg = add(p->gyro_avg, mul(diff, 0.1f));
    if (mag(diff) < STILL_BAND && mag(p->gyro_avg) < BIAS_MAX)
    {
        p->still += dt;
    }
    else
    {
        p->still = 0.0f;
    }
    if (p->still > STILL_TIME)
    {
        // resting: whatever the gyro reads is bias, so hold the heading
        p->bias = add(p->bias, mul(add(p->gyro_avg, mul(p->bias, -1.0f)), 0.05f));
        return (vec3){0, 0, 0};
    }
    return mul(add(raw, mul(p->bias, -1.0f)), DEG_TO_RAD);
}

static void update_voyage(log_pose_param_t *p, float dt)
{
    if (p->dawn < 0.0f)
    {
        p->elapsed += dt;
        if (p->elapsed >= p->voyage)
        {
            p->dawn = 0.0f;
        }
        return;
    }
    p->dawn += dt;
    if (p->dawn >= DAWN_RISE + DAWN_HOLD + DAWN_SET)
    {
        // set sail for the next island, 60 to 150 degrees to either side
        p->dawn = -1.0f;
        p->elapsed = 0.0f;
        p->island = (p->island + 1) % ISLAND_COUNT;
        p->turn = (60.0f + 90.0f * random_unit()) * DEG_TO_RAD;
        if (random_unit() < 0.5f)
        {
            p->turn = -p->turn;
        }
    }
}

void LogPoseUpdate(log_pose_param_t *p, const float acce[3], const float gyro[3], const float jerk[3], int64_t ts)
{
    vec3 a = {acce[0], acce[1], acce[2]};
    vec3 w = {gyro[0], gyro[1], gyro[2]};
    vec3 j = {jerk[0], jerk[1], jerk[2]};
    float amag = mag(a);

    if (!p->ready)
    {
        if (amag < 0.5f)
        {
            return; // no usable gravity reading yet
        }
        p->up = mul(a, 1.0f / amag);
        p->heading = any_perpendicular(p->up);
        p->needle = p->heading;
        p->gyro_avg = w;
        p->last_ts = ts;
        p->ready = true;
        return;
    }
    if (ts == p->last_ts)
    {
        return;
    }
    float dt = clampf((float)(ts - p->last_ts) / 1000000.0f, 0.0f, MAX_DT);
    p->last_ts = ts;
    p->clock += dt;
    if (p->clock > CLOCK_PERIOD / 2.0f)
    {
        p->clock -= CLOCK_PERIOD;
    }

    // Directions fixed in the room turn opposite to the globe
    vec3 rate = correct_gyro(p, w, dt);
    float speed = mag(rate);
    if (speed > 1e-5f)
    {
        vec3 axis = mul(rate, 1.0f / speed);
        float angle = -speed * dt;
        p->up = rotate_vec3(p->up, axis, angle);
        p->heading = rotate_vec3(p->heading, axis, angle);
        p->needle = rotate_vec3(p->needle, axis, angle);
        p->vel = rotate_vec3(p->vel, axis, angle);
    }
    // pull up toward gravity, but only when the globe is not being accelerated
    if (fabsf(amag - 1.0f) < 0.15f)
    {
        vec3 err = add(mul(a, 1.0f / amag), mul(p->up, -1.0f));
        p->up = unit(add(p->up, mul(err, fminf(2.0f * dt, 1.0f))), mul(a, 1.0f / amag));
    }
    // swing toward a new island
    float step = clampf(p->turn, -TURN_RATE * dt, TURN_RATE * dt);
    p->turn -= step;
    p->heading = rotate_vec3(p->heading, p->up, step);
    p->heading = unit(flatten(p->heading, p->up), any_perpendicular(p->up));

    // needle: a lightly damped spring on the surface of the globe, knocked by bumps
    vec3 side = cross(p->up, p->heading);
    vec3 target = add(p->heading, mul(p->up, NEEDLE_LIFT + TREMBLE * sinf(p->clock * 2.3f)));
    target = unit(add(target, mul(side, TREMBLE * sinf(p->clock * 3.7f))), p->heading);
    vec3 pull = flatten(add(target, mul(p->needle, -1.0f)), p->needle);
    p->vel = add(p->vel, mul(pull, SPRING_K * dt));
    p->vel = mul(p->vel, 1.0f - SPRING_C * dt);
    float bump = mag(j);
    if (bump > KICK_FLOOR)
    {
        float kick = fminf((bump - KICK_FLOOR) * KICK_GAIN, KICK_MAX);
        p->vel = add(p->vel, mul(j, kick / bump));
    }
    p->vel = flatten(p->vel, p->needle);
    float vmag = mag(p->vel);
    if (vmag > 2.0f * KICK_MAX)
    {
        p->vel = mul(p->vel, 2.0f * KICK_MAX / vmag);
    }
    p->needle = unit(add(p->needle, mul(p->vel, dt)), p->heading);

    update_voyage(p, dt);
}

void LogPoseRender(const log_pose_param_t *p, RGB *out)
{
    const palette_t *isl = &ISLANDS[p->island];
    vec3 side = cross(p->up, p->heading);
    float progress = clampf(p->elapsed / p->voyage, 0.0f, 1.0f);

    // the needle brightens through the voyage and breathes as the log starts to set
    float breath = smooth((progress - 0.6f) / 0.4f) * 0.35f;
    float level = 0.7f + 0.3f * progress;
    level *= 1.0f - breath * (0.5f + 0.5f * cosf(p->clock * 1.6f));
    RGB needle = lerp(&p->lamp, &isl->pal[isl->size / 2], 0.35f);

    // dawn spreads outward from the needle, then fades as a whole
    float front = 0.0f;
    float glow = 0.0f;
    if (p->dawn >= 0.0f)
    {
        front = smooth(p->dawn / DAWN_RISE) * (LP_PI + DAWN_EDGE);
        glow = 1.0f - smooth((p->dawn - DAWN_RISE - DAWN_HOLD) / DAWN_SET);
    }

    for (uint8_t idx = 0; idx < MAX_LED; idx++)
    {
        vec3 led = p->led[idx];
        float height = dot(led, p->up);
        // swell rolls along room-fixed directions
        float swell = 0.08f * sinf(4.0f * dot(led, p->heading) + 0.9f * p->clock)
                    + 0.05f * sinf(5.0f * dot(led, side) - 0.6f * p->clock);
        float depth = height - swell;
        RGB water = lerp(&p->abyss, &p->crest, smooth(depth + 1.0f));
        RGB c = lerp(&water, &p->sky, smooth(depth / 0.3f));

        float near = clampf(dot(led, p->needle), -1.0f, 1.0f);
        c = lerp(&c, &needle, level * expf(NEEDLE_FOCUS * (near - 1.0f)));

        if (glow > 0.0f)
        {
            float theta = acosf(near);
            float pos = theta / LP_PI * (float)(isl->size - 1);
            size_t pdx = (size_t)pos;
            if (pdx > isl->size - 2)
            {
                pdx = isl->size - 2;
            }
            RGB sun = lerp(&isl->pal[pdx], &isl->pal[pdx + 1], clampf(pos - (float)pdx, 0.0f, 1.0f));
            c = lerp(&c, &sun, glow * smooth((front - theta) / DAWN_EDGE));
        }
        out[idx] = c;
    }
}
