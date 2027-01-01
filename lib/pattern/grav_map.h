//
// grav_map.h
// Brenden Zounes
// 12/20/2026
//

#ifndef GRAV_MAP_H
#define GRAV_MAP_H
#include "led_control.h"
#include <stdint.h>
// emperically measured accelerometer mapping to LED index
static const float LED_GRAVITY[MAX_LED][3] = {
    {-0.116052f,  0.879062f, -0.466468f},  // LED 1
    {-0.122491f,  0.655821f, -0.747408f},  // LED 2
    {-0.146900f,  0.398039f, -0.907496f},  // LED 3
    {-0.154051f,  0.145721f, -0.978710f},  // LED 4
    {-0.117382f, -0.147053f, -0.984312f},  // LED 5
    {-0.125817f, -0.464216f, -0.879451f},  // LED 6
    {-0.153624f, -0.744659f, -0.652944f},  // LED 7
    {-0.137448f, -0.896699f, -0.428239f},  // LED 8
    {-0.113448f, -0.987997f, -0.130604f},  // LED 9
    {-0.022183f, -0.991327f,  0.144422f},  // LED 10
    { 0.060111f, -0.888966f,  0.456696f},  // LED 11
    { 0.037966f, -0.641129f,  0.765905f},  // LED 12
    { 0.126494f, -0.342443f,  0.931030f},  // LED 13
    { 0.125870f, -0.031845f,  0.991602f},  // LED 14
    { 0.152946f,  0.310654f,  0.938918f},  // LED 15
    { 0.084567f,  0.639266f,  0.765261f},  // LED 16
    { 0.058253f,  0.858399f,  0.513128f},  // LED 17
    { 0.463133f,  0.780940f,  0.425961f},  // LED 18
    { 0.614315f,  0.520680f,  0.597240f},  // LED 19
    { 0.633907f,  0.214617f,  0.745814f},  // LED 20
    { 0.642072f, -0.116813f,  0.760419f},  // LED 21
    { 0.550642f, -0.436685f,  0.714145f},  // LED 22
    { 0.486104f, -0.687670f,  0.540839f},  // LED 23
    { 0.309724f, -0.889230f,  0.339488f},  // LED 24
    { 0.404975f, -0.916442f, -0.013055f},  // LED 25
    { 0.714744f, -0.703742f, -0.012701f},  // LED 26
    { 0.871293f, -0.497754f, -0.023534f},  // LED 27
    { 0.988313f, -0.173500f, -0.040226f},  // LED 28
    { 0.987496f,  0.179052f, -0.022498f},  // LED 29
    { 0.894681f,  0.455580f, -0.019520f},  // LED 30
    { 0.730116f,  0.689220f, -0.000554f},  // LED 31
    { 0.368422f,  0.932650f,  0.034756f},  // LED 32
    { 0.026642f,  0.999126f,  0.083629f},  // LED 33
    {-0.277816f,  0.958196f,  0.099264f},  // LED 34
    {-0.610552f,  0.788390f,  0.108860f},  // LED 35
    {-0.825967f,  0.564038f,  0.081656f},  // LED 36
    {-0.958937f,  0.287620f,  0.066560f},  // LED 37
    {-0.997884f, -0.069217f,  0.067118f},  // LED 38
    {-0.943338f, -0.338412f,  0.054284f},  // LED 39
    {-0.775182f, -0.634205f,  0.046624f},  // LED 40
    {-0.515989f, -0.859839f,  0.005406f},  // LED 41
    {-0.450998f, -0.777240f, -0.439234f},  // LED 42
    {-0.554066f, -0.581502f, -0.595201f},  // LED 43
    {-0.668577f, -0.287950f, -0.686490f},  // LED 44
    {-0.776824f,  0.005286f, -0.631312f},  // LED 45
    {-0.814407f,  0.269109f, -0.517781f},  // LED 46
    {-0.692675f,  0.554402f, -0.462271f},  // LED 47
    {-0.448099f,  0.830145f, -0.331885f},  // LED 48
    { 0.268691f,  0.846264f, -0.463708f},  // LED 49
    { 0.452551f,  0.592708f, -0.665403f},  // LED 50
    { 0.599680f,  0.306367f, -0.739901f},  // LED 51
    { 0.683899f,  0.041172f, -0.729526f},  // LED 52
    { 0.697245f, -0.227272f, -0.681378f},  // LED 53
    { 0.627328f, -0.485918f, -0.610247f},  // LED 54
    { 0.411684f, -0.774366f, -0.482615f},  // LED 55
    {-0.394757f, -0.907384f,  0.160258f},  // LED 56
    {-0.594444f, -0.693406f,  0.410370f},  // LED 57
    {-0.661916f, -0.464320f,  0.593965f},  // LED 58
    {-0.662237f, -0.177248f,  0.732278f},  // LED 59
    {-0.589936f,  0.157221f,  0.794887f},  // LED 60
    {-0.466460f,  0.497278f,  0.736715f},  // LED 61
    {-0.267729f,  0.789865f,  0.558698f},  // LED 62
};

typedef struct 
{
    uint8_t ldx;
    float distance;
} gravity_frame_t;

typedef struct
{
    float x;
    float y;
    float z;
} vec3;

float dot(vec3 a, vec3 b);
vec3 cross(vec3 a, vec3 b);
vec3 add(vec3 a, vec3 b);
vec3 mul(vec3 a, float k);
float mag(vec3 a);
vec3 rotate_vec3(vec3 v, vec3 axis, float angle);


float calc_grav_distance(const float x, const float y, const float z, uint8_t ldx);
uint8_t calc_apex(const float x, const float y, const float z);
uint8_t calc_closest(vec3 pos);
float calc_grav_angle_deg(vec3 pos, vec3 ref);
led_mask_t calc_in_range(const float x, const float y, const float z, float range);
led_mask_t calc_out_range(const float x, const float y, const float z, float range);
led_mask_t calc_within_range(const float x, const float y, const float z, float upper, float lower);


#endif