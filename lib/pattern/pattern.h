//
// pattern.h
// Brenden Zounes
// 12/18/2026
//
#ifndef PATTERN_H
#define PATTERN_H

#define ENABLE_DEBUG_PATTERN 0

#include <inttypes.h>
#include <stdio.h>
#include "led_control.h"
#include "palette.h"
#include "grav_map.h"
#include "log_pose.h"
#include "fire.h"
#include "rotate.h"
#include "solar.h"
#include "snow.h"
#include "sparkle.h"
#include "full.h"
#include "led_mapping.h"
#include "pulse.h"

#if ENABLE_DEBUG_PATTERN
#define PATTERN_COUNT 9
#else
#define PATTERN_COUNT 8
#endif

pattern_t *BuildFullPattern(void);
pattern_t *BuildFire(void);
pattern_t *BuildRotate(void);
pattern_t *BuildSnowGlobe(void);
pattern_t *BuildSparkle(void);
pattern_t *BuildSolarCycle(void);
pattern_t *BuildLogPose(void);
pattern_t *BuildLMap(void);
pattern_t *BuildPulse(void);
pattern_t **BuildAllPatterns(void);

#endif 
