/*
 * Digital filters for flight controller
 * Based on Betaflight's src/main/common/filter.h
 *
 * Implements:
 * - PT1/PT2/PT3: First/second/third order low-pass filters (cascaded RC)
 * - Biquad: Second-order IIR filter (LPF, notch, bandpass)
 * - Slew limiter: Rate-of-change limiter
 * - Moving average: Lagged moving average filter
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

// Forward declaration for filter function pointer
struct filter_s;
typedef struct filter_s filter_t;
typedef float (*filterApplyFnPtr)(filter_t *filter, float input);

// Low-pass filter type selection
typedef enum {
    FILTER_PT1 = 0,
    FILTER_BIQUAD,
    FILTER_PT2,
    FILTER_PT3,
} lowpassFilterType_e;

// Biquad filter type selection
typedef enum {
    FILTER_LPF,    // 2nd order Butterworth section
    FILTER_NOTCH,  // Notch (band-reject) filter
    FILTER_BPF,    // Band-pass filter
} biquadFilterType_e;

/*
 * PT1 Filter - First order low-pass (single pole RC filter)
 *
 * Transfer function: H(s) = 1 / (1 + s/ω)
 * Discrete: y[n] = y[n-1] + k * (x[n] - y[n-1])
 *
 * -3dB at cutoff frequency, -20dB/decade rolloff
 * Adds up to 90° phase lag
 */
typedef struct pt1Filter_s {
    float state;  // Previous output (y[n-1])
    float k;      // Filter coefficient: k = ω*dT / (1 + ω*dT)
} pt1Filter_t;

/*
 * PT2 Filter - Second order low-pass (two cascaded PT1 filters)
 *
 * -3dB at cutoff (with correction factor), -40dB/decade rolloff
 * Adds up to 180° phase lag
 */
typedef struct pt2Filter_s {
    float state;   // Output of second stage
    float state1;  // Output of first stage
    float k;       // Filter coefficient (with cutoff correction)
} pt2Filter_t;

/*
 * PT3 Filter - Third order low-pass (three cascaded PT1 filters)
 *
 * -3dB at cutoff (with correction factor), -60dB/decade rolloff
 * Adds up to 270° phase lag
 */
typedef struct pt3Filter_s {
    float state;   // Output of third stage
    float state1;  // Output of first stage
    float state2;  // Output of second stage
    float k;       // Filter coefficient (with cutoff correction)
} pt3Filter_t;

/*
 * Biquad Filter - Second order IIR filter
 *
 * General form: H(z) = (b0 + b1*z^-1 + b2*z^-2) / (1 + a1*z^-1 + a2*z^-2)
 *
 * Can implement:
 * - Low-pass (Butterworth): smooth frequency response, -40dB/decade
 * - Notch: removes specific frequency band
 * - Band-pass: passes specific frequency band
 */
typedef struct biquadFilter_s {
    float b0, b1, b2;  // Numerator coefficients (feedforward)
    float a1, a2;      // Denominator coefficients (feedback)
    float x1, x2;      // Input delay line (x[n-1], x[n-2])
    float y1, y2;      // Output delay line (y[n-1], y[n-2])
    float weight;      // Crossfade weight for dynamic enable/disable
} biquadFilter_t;

/*
 * Slew Filter - Rate limiter
 *
 * Limits how fast the output can change to prevent sudden spikes.
 * Only active when signal exceeds threshold.
 */
typedef struct slewFilter_s {
    float state;       // Previous output
    float slewLimit;   // Maximum change per sample
    float threshold;   // Activation threshold
} slewFilter_t;

/*
 * Lagged Moving Average - Simple FIR averaging filter
 *
 * y[n] = (1/N) * Σ x[n-i] for i=0 to N-1
 *
 * Provides smooth output with constant group delay.
 */
typedef struct laggedMovingAverage_s {
    uint16_t movingWindowIndex;  // Current position in circular buffer
    uint16_t windowSize;         // Number of samples to average
    float movingSum;             // Running sum of buffer
    float *buf;                  // Circular buffer (caller allocated)
    bool primed;                 // True after buffer is full
} laggedMovingAverage_t;

// Null filter - passes input through unchanged
float nullFilterApply(filter_t *filter, float input);

// PT1 filter functions
float pt1FilterGain(float f_cut, float dT);
void pt1FilterInit(pt1Filter_t *filter, float k);
void pt1FilterUpdateCutoff(pt1Filter_t *filter, float k);
float pt1FilterApply(pt1Filter_t *filter, float input);

// PT2 filter functions
float pt2FilterGain(float f_cut, float dT);
void pt2FilterInit(pt2Filter_t *filter, float k);
void pt2FilterUpdateCutoff(pt2Filter_t *filter, float k);
float pt2FilterApply(pt2Filter_t *filter, float input);

// PT3 filter functions
float pt3FilterGain(float f_cut, float dT);
void pt3FilterInit(pt3Filter_t *filter, float k);
void pt3FilterUpdateCutoff(pt3Filter_t *filter, float k);
float pt3FilterApply(pt3Filter_t *filter, float input);

// Biquad filter functions
float filterGetNotchQ(float centerFreq, float cutoffFreq);
void biquadFilterInitLPF(biquadFilter_t *filter, float filterFreq, uint32_t refreshRate);
void biquadFilterInit(biquadFilter_t *filter, float filterFreq, uint32_t refreshRate, float Q, biquadFilterType_e filterType, float weight);
void biquadFilterUpdate(biquadFilter_t *filter, float filterFreq, uint32_t refreshRate, float Q, biquadFilterType_e filterType, float weight);
float biquadFilterApplyDF1(biquadFilter_t *filter, float input);
float biquadFilterApply(biquadFilter_t *filter, float input);

// Slew filter functions
void slewFilterInit(slewFilter_t *filter, float slewLimit, float threshold);
float slewFilterApply(slewFilter_t *filter, float input);

// Moving average functions
void laggedMovingAverageInit(laggedMovingAverage_t *filter, uint16_t windowSize, float *buf);
float laggedMovingAverageUpdate(laggedMovingAverage_t *filter, float input);
