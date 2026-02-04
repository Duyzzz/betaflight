/*
 * Simplified math utilities for sample code
 * Based on Betaflight's src/main/common/maths.h
 */

#pragma once

#include <stdint.h>
#include <math.h>

// Square macro
#ifndef sq
#define sq(x) ((x)*(x))
#endif

// Pi as float
#define M_PIf 3.14159265358979323846f

// Degrees to radians conversion factor
#define RAD (M_PIf / 180.0f)

// Min/Max macros (GCC extension version)
#ifndef MIN
#define MIN(a,b) \
  __extension__ ({ __typeof__ (a) _a = (a); \
  __typeof__ (b) _b = (b); \
  _a < _b ? _a : _b; })
#endif

#ifndef MAX
#define MAX(a,b) \
  __extension__ ({ __typeof__ (a) _a = (a); \
  __typeof__ (b) _b = (b); \
  _a > _b ? _a : _b; })
#endif

// For simplicity, use standard library trig functions
// In Betaflight these are fast approximations for performance on MCU
#define sin_approx(x) sinf(x)
#define cos_approx(x) cosf(x)

// Constrain float to range
static inline float constrainf(float amt, float low, float high)
{
    if (amt < low)
        return low;
    else if (amt > high)
        return high;
    else
        return amt;
}
