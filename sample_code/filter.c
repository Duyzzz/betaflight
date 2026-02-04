/*
 * Digital filters for flight controller
 * Based on Betaflight's src/main/common/filter.c
 */

#include <stdbool.h>
#include <string.h>
#include <math.h>

#include "platform.h"
#include "maths.h"
#include "filter.h"

// Butterworth Q factor for 2nd order: 1/sqrt(2) ≈ 0.7071
#define BIQUAD_Q (1.0f / sqrtf(2.0f))

// Cutoff correction factors for cascaded PT filters
// These shift the cutoff frequency so -3dB point matches the specified frequency
// Correction = 1 / sqrt(2^(1/n) - 1) where n is filter order
#define CUTOFF_CORRECTION_PT2 1.553773974f  // For 2nd order
#define CUTOFF_CORRECTION_PT3 1.961459177f  // For 3rd order

//==============================================================================
// Null Filter - passthrough
//==============================================================================

float nullFilterApply(filter_t *filter, float input)
{
    UNUSED(filter);
    return input;
}

//==============================================================================
// PT1 Filter - First Order Low Pass
//==============================================================================

/*
 * Calculate PT1 filter coefficient from cutoff frequency and sample time
 *
 * From analog RC low-pass: H(s) = 1 / (1 + sRC) where ω = 1/RC = 2πf_cut
 * Discretized using bilinear transform (Tustin's method):
 *   k = ω*dT / (1 + ω*dT)
 *
 * As f_cut → 0, k → 0 (more filtering)
 * As f_cut → ∞, k → 1 (no filtering)
 */
FAST_CODE_NOINLINE float pt1FilterGain(float f_cut, float dT)
{
    float omega = 2.0f * M_PIf * f_cut * dT;
    return omega / (omega + 1.0f);
}

void pt1FilterInit(pt1Filter_t *filter, float k)
{
    filter->state = 0.0f;
    filter->k = k;
}

void pt1FilterUpdateCutoff(pt1Filter_t *filter, float k)
{
    filter->k = k;
}

/*
 * Apply PT1 filter to input sample
 *
 * Difference equation: y[n] = y[n-1] + k * (x[n] - y[n-1])
 * Equivalent to:       y[n] = (1-k) * y[n-1] + k * x[n]
 *
 * This is exponential smoothing / single-pole IIR filter
 */
FAST_CODE float pt1FilterApply(pt1Filter_t *filter, float input)
{
    filter->state = filter->state + filter->k * (input - filter->state);
    return filter->state;
}

//==============================================================================
// PT2 Filter - Second Order Low Pass (cascaded PT1)
//==============================================================================

/*
 * Calculate PT2 filter coefficient
 * Uses cutoff correction so -3dB point matches specified frequency
 */
FAST_CODE float pt2FilterGain(float f_cut, float dT)
{
    return pt1FilterGain(f_cut * CUTOFF_CORRECTION_PT2, dT);
}

void pt2FilterInit(pt2Filter_t *filter, float k)
{
    filter->state = 0.0f;
    filter->state1 = 0.0f;
    filter->k = k;
}

void pt2FilterUpdateCutoff(pt2Filter_t *filter, float k)
{
    filter->k = k;
}

/*
 * Apply PT2 filter - two cascaded PT1 stages
 *
 * Stage 1: state1 = state1 + k * (input - state1)
 * Stage 2: state  = state  + k * (state1 - state)
 */
FAST_CODE float pt2FilterApply(pt2Filter_t *filter, float input)
{
    filter->state1 = filter->state1 + filter->k * (input - filter->state1);
    filter->state = filter->state + filter->k * (filter->state1 - filter->state);
    return filter->state;
}

//==============================================================================
// PT3 Filter - Third Order Low Pass (cascaded PT1)
//==============================================================================

FAST_CODE float pt3FilterGain(float f_cut, float dT)
{
    return pt1FilterGain(f_cut * CUTOFF_CORRECTION_PT3, dT);
}

void pt3FilterInit(pt3Filter_t *filter, float k)
{
    filter->state = 0.0f;
    filter->state1 = 0.0f;
    filter->state2 = 0.0f;
    filter->k = k;
}

void pt3FilterUpdateCutoff(pt3Filter_t *filter, float k)
{
    filter->k = k;
}

/*
 * Apply PT3 filter - three cascaded PT1 stages
 */
FAST_CODE float pt3FilterApply(pt3Filter_t *filter, float input)
{
    filter->state1 = filter->state1 + filter->k * (input - filter->state1);
    filter->state2 = filter->state2 + filter->k * (filter->state1 - filter->state2);
    filter->state = filter->state + filter->k * (filter->state2 - filter->state);
    return filter->state;
}

//==============================================================================
// Biquad Filter - Second Order IIR
//==============================================================================

/*
 * Calculate Q factor for notch filter given center and cutoff frequencies
 *
 * Q = f0 / bandwidth = f0 / (f2 - f1)
 * where f2 = f0²/f1 (geometric relationship)
 */
float filterGetNotchQ(float centerFreq, float cutoffFreq)
{
    return centerFreq * cutoffFreq / (centerFreq * centerFreq - cutoffFreq * cutoffFreq);
}

/*
 * Initialize biquad as 2nd order Butterworth low-pass filter
 */
void biquadFilterInitLPF(biquadFilter_t *filter, float filterFreq, uint32_t refreshRate)
{
    biquadFilterInit(filter, filterFreq, refreshRate, BIQUAD_Q, FILTER_LPF, 1.0f);
}

void biquadFilterInit(biquadFilter_t *filter, float filterFreq, uint32_t refreshRate, float Q, biquadFilterType_e filterType, float weight)
{
    biquadFilterUpdate(filter, filterFreq, refreshRate, Q, filterType, weight);

    // Zero initial samples
    filter->x1 = filter->x2 = 0;
    filter->y1 = filter->y2 = 0;
}

/*
 * Update biquad filter coefficients
 *
 * Uses cookbook formulas from:
 * http://www.musicdsp.org/files/Audio-EQ-Cookbook.txt
 *
 * refreshRate is in microseconds (loop time)
 */
FAST_CODE void biquadFilterUpdate(biquadFilter_t *filter, float filterFreq, uint32_t refreshRate, float Q, biquadFilterType_e filterType, float weight)
{
    // Calculate normalized angular frequency
    // ω = 2π * f * Ts where Ts = refreshRate * 1e-6
    const float omega = 2.0f * M_PIf * filterFreq * refreshRate * 0.000001f;
    const float sn = sin_approx(omega);
    const float cs = cos_approx(omega);
    const float alpha = sn / (2.0f * Q);

    switch (filterType) {
    case FILTER_LPF:
        // Low-pass filter coefficients (Butterworth when Q = 1/sqrt(2))
        // H(s) = 1 / (s² + s/Q + 1)
        filter->b1 = 1 - cs;
        filter->b0 = filter->b1 * 0.5f;
        filter->b2 = filter->b0;
        filter->a1 = -2 * cs;
        filter->a2 = 1 - alpha;
        break;
    case FILTER_NOTCH:
        // Notch filter coefficients
        // H(s) = (s² + 1) / (s² + s/Q + 1)
        filter->b0 = 1;
        filter->b1 = -2 * cs;
        filter->b2 = 1;
        filter->a1 = filter->b1;
        filter->a2 = 1 - alpha;
        break;
    case FILTER_BPF:
        // Band-pass filter coefficients
        // H(s) = (s/Q) / (s² + s/Q + 1)
        filter->b0 = alpha;
        filter->b1 = 0;
        filter->b2 = -alpha;
        filter->a1 = -2 * cs;
        filter->a2 = 1 - alpha;
        break;
    }

    // Normalize by a0 = 1 + alpha
    const float a0 = 1 + alpha;
    filter->b0 /= a0;
    filter->b1 /= a0;
    filter->b2 /= a0;
    filter->a1 /= a0;
    filter->a2 /= a0;

    filter->weight = weight;
}

/*
 * Apply biquad filter using Direct Form 1
 *
 * y[n] = b0*x[n] + b1*x[n-1] + b2*x[n-2] - a1*y[n-1] - a2*y[n-2]
 *
 * DF1 is slightly less precise than DF2 but handles dynamic coefficient
 * changes better (important for adaptive filtering)
 */
FAST_CODE float biquadFilterApplyDF1(biquadFilter_t *filter, float input)
{
    const float result = filter->b0 * input + filter->b1 * filter->x1 + filter->b2 * filter->x2
                       - filter->a1 * filter->y1 - filter->a2 * filter->y2;

    // Shift delay lines
    filter->x2 = filter->x1;
    filter->x1 = input;
    filter->y2 = filter->y1;
    filter->y1 = result;

    return result;
}

/*
 * Apply biquad filter using Direct Form 2 (transposed)
 *
 * More efficient (fewer multiplies) and better numerical precision,
 * but can't handle coefficient changes mid-stream as well as DF1
 */
FAST_CODE float biquadFilterApply(biquadFilter_t *filter, float input)
{
    const float result = filter->b0 * input + filter->x1;

    filter->x1 = filter->b1 * input - filter->a1 * result + filter->x2;
    filter->x2 = filter->b2 * input - filter->a2 * result;

    return result;
}

//==============================================================================
// Slew Filter - Rate Limiter
//==============================================================================

void slewFilterInit(slewFilter_t *filter, float slewLimit, float threshold)
{
    filter->state = 0.0f;
    filter->slewLimit = slewLimit;
    filter->threshold = threshold;
}

/*
 * Apply slew rate limiting
 *
 * When signal is above threshold: only allow increases up to slewLimit
 * When signal is below -threshold: only allow decreases up to slewLimit
 * Otherwise: pass through unchanged
 *
 * Used to reject noise spikes on gyro signals
 */
FAST_CODE float slewFilterApply(slewFilter_t *filter, float input)
{
    if (filter->state >= filter->threshold) {
        if (input >= filter->state - filter->slewLimit) {
            filter->state = input;
        }
    } else if (filter->state <= -filter->threshold) {
        if (input <= filter->state + filter->slewLimit) {
            filter->state = input;
        }
    } else {
        filter->state = input;
    }
    return filter->state;
}

//==============================================================================
// Moving Average Filter
//==============================================================================

void laggedMovingAverageInit(laggedMovingAverage_t *filter, uint16_t windowSize, float *buf)
{
    filter->movingWindowIndex = 0;
    filter->windowSize = windowSize;
    filter->buf = buf;
    filter->movingSum = 0;
    memset(filter->buf, 0, windowSize * sizeof(float));
    filter->primed = false;
}

/*
 * Update moving average filter
 *
 * Maintains running sum for efficiency (O(1) per sample)
 * Returns average of all samples in window
 */
FAST_CODE float laggedMovingAverageUpdate(laggedMovingAverage_t *filter, float input)
{
    // Remove oldest sample from sum, add new sample
    filter->movingSum -= filter->buf[filter->movingWindowIndex];
    filter->buf[filter->movingWindowIndex] = input;
    filter->movingSum += input;

    // Advance circular buffer index
    if (++filter->movingWindowIndex == filter->windowSize) {
        filter->movingWindowIndex = 0;
        filter->primed = true;
    }

    // Divide by actual number of samples (handles startup condition)
    const uint16_t denom = filter->primed ? filter->windowSize : filter->movingWindowIndex;
    return filter->movingSum / denom;
}
