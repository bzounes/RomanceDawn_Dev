//
// pattern.h
// Brenden Zounes
// 12/18/2026
//
#ifndef PATTERN_H
#define PATTERN_H

#include <inttypes.h>
#include <stdio.h>
#include "led_control.h"

pattern_t *BuildChasePattern(void);
pattern_t *BuildFullPattern(void);

#endif 
