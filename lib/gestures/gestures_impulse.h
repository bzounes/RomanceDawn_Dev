//
// gestures_impulse.h
// Brenden Zounes
// 12/17/2026
// For detecting gesture based impulses
#ifndef GESTURES_IMPULSE_H
#define GESTURES_IMPULSE_H
#include <stdint.h>
#include "gestures_common.h"

// impulse detection
#define IMP_THRESH 1.25
#define IMP_DURATION 100000
#define IMP_BASELINE 1.00
#define STEADY_THRESH 750000

// Impulse description
typedef struct 
{
    int64_t start;
    float a_max;
} gesture_impulse_t;

typedef struct 
{
    uint8_t imp_count;
    bool imp_active;
    int64_t imp_train_end;
    gesture_impulse_t *imp;
} gesture_imp_train_t;



gesture_impulse_t *gesture_impulse_init(void);
gesture_imp_train_t *gesture_imp_train_init(void);
void reset_impulse(gesture_impulse_t *imp);
void reset_imp_train(gesture_imp_train_t *it);
uint8_t track_impulses(gesture_frame_t *f, gesture_imp_train_t *it);
#endif