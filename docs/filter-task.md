# TASK_FILTER Execution

This document describes the complete execution flow of TASK_FILTER, the gyro filtering pipeline that processes raw samples into clean data for the PID controller.

## Table of Contents

- [Overview](#overview)
- [Filter Pipeline Diagram](#filter-pipeline-diagram)
- [Entry Point](#entry-point)
- [Stage 1: Downsampling](#stage-1-downsampling)
- [Stage 2: RPM Filter](#stage-2-rpm-filter)
- [Stage 3-4: Static Notch Filters](#stage-3-4-static-notch-filters)
- [Stage 5: Primary Lowpass Filter](#stage-5-primary-lowpass-filter)
- [Stage 6: Dynamic Notch Filter](#stage-6-dynamic-notch-filter)
- [Filter Type Implementations](#filter-type-implementations)
- [Dynamic Lowpass Cutoff](#dynamic-lowpass-cutoff)
- [Filter Comparison](#filter-comparison)
- [Timing](#timing)
- [Source File Reference](#source-file-reference)

---

## Overview

TASK_FILTER runs immediately after TASK_GYRO at the same rate (typically 8kHz). Its job is to:

1. Downsample accumulated gyro samples
2. Remove motor noise (RPM filter)
3. Remove frame resonances (notch filters)
4. Remove high-frequency noise (lowpass filter)
5. Adapt to changing noise conditions (dynamic notch)

The output `gyro.gyroADCf[]` is the clean gyro signal used by the PID controller.

---

## Filter Pipeline Diagram

```
┌─────────────────────────────────────────────────────────────────────┐
│  INPUT: gyro.sampleSum[] / gyro.sampleCount                        │
│         (accumulated by TASK_GYRO)                                  │
└───────────────────────────┬─────────────────────────────────────────┘
                            │
                            ▼ Stage 1: Downsampling
┌─────────────────────────────────────────────────────────────────────┐
│  gyroADCf = sampleSum[axis] / sampleCount                          │
│  OR                                                                 │
│  gyroADCf = sampleSum[axis]  (if lowpass2 downsampling enabled)    │
│                                                                     │
│  Converts multiple gyro samples to single value                    │
└───────────────────────────┬─────────────────────────────────────────┘
                            │
                            ▼ Stage 2: RPM Filter (optional)
┌─────────────────────────────────────────────────────────────────────┐
│  for each motor:                                                    │
│    for each harmonic (1st, 2nd, 3rd...):                           │
│      gyroADCf = biquadNotch(gyroADCf, motorRPM * harmonic)         │
│                                                                     │
│  Removes motor vibration at exact RPM frequencies                   │
│  Requires bidirectional DShot telemetry                            │
└───────────────────────────┬─────────────────────────────────────────┘
                            │
                            ▼ Stage 3: Static Notch 1 (optional)
┌─────────────────────────────────────────────────────────────────────┐
│  gyroADCf = biquadNotchFilter(&notchFilter1[axis], gyroADCf)       │
│                                                                     │
│  Fixed frequency notch for known resonance (e.g., 260Hz)           │
└───────────────────────────┬─────────────────────────────────────────┘
                            │
                            ▼ Stage 4: Static Notch 2 (optional)
┌─────────────────────────────────────────────────────────────────────┐
│  gyroADCf = biquadNotchFilter(&notchFilter2[axis], gyroADCf)       │
│                                                                     │
│  Second fixed frequency notch for another resonance                │
└───────────────────────────┬─────────────────────────────────────────┘
                            │
                            ▼ Stage 5: Primary Lowpass
┌─────────────────────────────────────────────────────────────────────┐
│  gyroADCf = lowpassFilter(&lowpassFilter[axis], gyroADCf)          │
│                                                                     │
│  PT1, PT2, PT3, or Biquad filter                                   │
│  Cutoff can be dynamic (increases with throttle)                   │
│  Typical range: 100-300Hz                                          │
└───────────────────────────┬─────────────────────────────────────────┘
                            │
                            ▼ Stage 6: Dynamic Notch (optional)
┌─────────────────────────────────────────────────────────────────────┐
│  dynNotchPush(axis, gyroADCf)      // Feed to SDFT analysis        │
│  gyroADCf = dynNotchFilter(axis, gyroADCf)                         │
│                                                                     │
│  1-4 notch filters that automatically track noise peaks            │
│  Uses Sliding DFT to detect frequencies in real-time              │
└───────────────────────────┬─────────────────────────────────────────┘
                            │
                            ▼ Final Output
┌─────────────────────────────────────────────────────────────────────┐
│  gyro.gyroADCf[axis] = gyroADCf                                    │
│                                                                     │
│  Clean gyro signal ready for PID controller                        │
└─────────────────────────────────────────────────────────────────────┘
```

---

## Entry Point

**File:** `src/main/fc/core.c:1374-1379`

```c
FAST_CODE void taskFiltering(timeUs_t currentTimeUs)
{
#ifdef USE_DSHOT_TELEMETRY
    updateDshotTelemetry();  // Decode motor RPM for RPM filter
#endif
    gyroFiltering(currentTimeUs);
}
```

**File:** `src/main/sensors/gyro.c:463`

```c
FAST_CODE void gyroFiltering(timeUs_t currentTimeUs)
{
    if (gyro.gyroDebugMode == DEBUG_NONE) {
        filterGyro();           // Normal path
    } else {
        filterGyroDebug();      // With debug output
    }

#ifdef USE_DYN_NOTCH_FILTER
    if (isDynNotchActive()) {
        dynNotchUpdate();       // Update dynamic notch frequencies
    }
#endif
}
```

---

## Stage 1: Downsampling

**File:** `src/main/sensors/gyro_filter_impl.c:32-43`

Converts accumulated samples from TASK_GYRO into a single value.

### Simple Averaging Mode

```c
if (gyro.sampleCount) {
    gyroADCf = gyro.sampleSum[axis] / gyro.sampleCount;
}
gyro.sampleSum[axis] = 0;  // Reset for next cycle
```

Example with 8kHz gyro, 4kHz filter:
- TASK_GYRO runs twice, accumulates 2 samples
- TASK_FILTER averages: `(sample1 + sample2) / 2`

### Lowpass2 Downsampling Mode

```c
if (gyro.downsampleFilterEnabled) {
    gyroADCf = gyro.sampleSum[axis];  // Already filtered in TASK_GYRO
}
```

When enabled, TASK_GYRO applies a lowpass filter during accumulation instead of simple summing. This provides better anti-aliasing.

---

## Stage 2: RPM Filter

**File:** `src/main/flight/rpm_filter.c:171`

Removes motor vibration noise at the exact frequencies of motor rotation.

```c
FAST_CODE float rpmFilterApply(const int axis, float value)
{
    for (int i = 0; i < rpmFilter.numHarmonics; i++) {
        if (rpmFilter.weights[i] <= 0.0f) {
            continue;
        }
        for (int motor = 0; motor < getMotorCount(); motor++) {
            value = biquadFilterApplyDF1Weighted(
                &rpmFilter.notch[axis][motor][i], value);
        }
    }
    return value;
}
```

### How It Works

1. ESC telemetry reports motor RPM via bidirectional DShot
2. Convert RPM to frequency: `freq = RPM / 60`
3. Place notch filters at fundamental and harmonics:
   - 1st harmonic: `RPM / 60` Hz
   - 2nd harmonic: `2 × RPM / 60` Hz
   - 3rd harmonic: `3 × RPM / 60` Hz

### Example

Motor spinning at 24,000 RPM:
- Fundamental: 24000 / 60 = 400 Hz
- 2nd harmonic: 800 Hz
- 3rd harmonic: 1200 Hz

### Filter Structure

```c
// rpm_filter.c:57
biquadFilter_t notch[XYZ_AXIS_COUNT][MAX_SUPPORTED_MOTORS][RPM_FILTER_HARMONICS_MAX];
```

For a quadcopter with 3 harmonics: 3 axes × 4 motors × 3 harmonics = **36 notch filters**

### Configuration

| Parameter | Description |
|-----------|-------------|
| `rpm_filter_harmonics` | Number of harmonics (0-3) |
| `rpm_filter_q` | Q factor (narrowness of notch) |
| `rpm_filter_min_hz` | Minimum frequency (fade out below) |
| `rpm_filter_fade_range_hz` | Fade range for smooth enable/disable |

---

## Stage 3-4: Static Notch Filters

**File:** `src/main/sensors/gyro_filter_impl.c:56-57`

```c
gyroADCf = gyro.notchFilter1ApplyFn((filter_t *)&gyro.notchFilter1[axis], gyroADCf);
gyroADCf = gyro.notchFilter2ApplyFn((filter_t *)&gyro.notchFilter2[axis], gyroADCf);
```

### Purpose

Remove known fixed-frequency resonances:
- Frame resonance (often 200-300Hz)
- Prop resonance
- Motor mount resonance

### Initialization

**File:** `src/main/sensors/gyro_init.c:97-125`

```c
void gyroInitFilterNotch1(uint16_t notchHz, uint16_t notchCutoffHz)
{
    gyro.notchFilter1ApplyFn = (filterApplyFnPtr)biquadFilterApply;

    const float notchQ = filterGetNotchQ(notchHz, notchCutoffHz);

    for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
        biquadFilterInit(&gyro.notchFilter1[axis],
                        notchHz,
                        gyro.targetLooptime,
                        notchQ,
                        FILTER_NOTCH,
                        1.0f);
    }
}
```

### Q Factor

The Q factor determines notch width:
- Higher Q = narrower notch (more precise, less phase lag)
- Lower Q = wider notch (catches more frequencies, more phase lag)

```c
// filter.c:166
float filterGetNotchQ(float centerFreq, float cutoffFreq)
{
    return centerFreq * cutoffFreq / (centerFreq * centerFreq - cutoffFreq * cutoffFreq);
}
```

### Configuration

| Parameter | Description |
|-----------|-------------|
| `gyro_notch1_hz` | Center frequency of notch 1 |
| `gyro_notch1_cutoff` | Cutoff frequency (determines Q) |
| `gyro_notch2_hz` | Center frequency of notch 2 |
| `gyro_notch2_cutoff` | Cutoff frequency (determines Q) |

---

## Stage 5: Primary Lowpass Filter

**File:** `src/main/sensors/gyro_filter_impl.c:58`

```c
gyroADCf = gyro.lowpassFilterApplyFn((filter_t *)&gyro.lowpassFilter[axis], gyroADCf);
```

### Supported Filter Types

**File:** `src/main/sensors/gyro_init.c:159-194`

#### PT1 (First-Order)

```c
case FILTER_PT1:
    *lowpassFilterApplyFn = (filterApplyFnPtr)pt1FilterApply;
    for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
        pt1FilterInit(&lowpassFilter[axis].pt1FilterState,
                     pt1FilterGain(lpfHz, gyroDt));
    }
    break;
```

#### PT2 (Second-Order)

```c
case FILTER_PT2:
    *lowpassFilterApplyFn = (filterApplyFnPtr)pt2FilterApply;
    for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
        pt2FilterInit(&lowpassFilter[axis].pt2FilterState,
                     pt2FilterGain(lpfHz, gyroDt));
    }
    break;
```

#### PT3 (Third-Order)

```c
case FILTER_PT3:
    *lowpassFilterApplyFn = (filterApplyFnPtr)pt3FilterApply;
    for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
        pt3FilterInit(&lowpassFilter[axis].pt3FilterState,
                     pt3FilterGain(lpfHz, gyroDt));
    }
    break;
```

#### Biquad (IIR Second-Order)

```c
case FILTER_BIQUAD:
    *lowpassFilterApplyFn = (filterApplyFnPtr)biquadFilterApplyDF1;
    for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
        biquadFilterInitLPF(&lowpassFilter[axis].biquadFilterState,
                           lpfHz, looptime);
    }
    break;
```

### Configuration

| Parameter | Description |
|-----------|-------------|
| `gyro_lpf1_type` | Filter type (PT1, PT2, PT3, BIQUAD) |
| `gyro_lpf1_static_hz` | Static cutoff frequency |
| `gyro_lpf1_dyn_min_hz` | Dynamic minimum cutoff |
| `gyro_lpf1_dyn_max_hz` | Dynamic maximum cutoff |

---

## Stage 6: Dynamic Notch Filter

**File:** `src/main/flight/dyn_notch_filter.c`

Automatically detects and removes noise peaks using frequency analysis.

### Sample Accumulation

```c
// dyn_notch_filter.c:207
FAST_CODE void dynNotchPush(const int axis, const float sample)
{
    sampleAccumulator[axis] += sample;
}
```

### Filter Application

```c
// dyn_notch_filter.c:406
FAST_CODE float dynNotchFilter(const int axis, float value)
{
    for (int p = 0; p < dynNotch.count; p++) {
        value = biquadFilterApplyDF1(&dynNotch.notch[axis][p], value);
    }
    return value;
}
```

### Update Process

**File:** `src/main/flight/dyn_notch_filter.c:215`

Runs at reduced rate (~666Hz at 8kHz PID) using a 4-step state machine:

```c
void dynNotchUpdate(void)
{
    // Downsample accumulated samples
    if (sampleIndex == sampleCount) {
        for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
            sampleAvg[axis] = sampleAccumulator[axis] * sampleCountRcp;
            sampleAccumulator[axis] = 0;
        }
        state.tick = DYN_NOTCH_CALC_TICKS;  // Start 4-step process
    }

    // 4-step state machine per axis:
    switch (state.step) {
    case STEP_WINDOW:
        // Apply window function to SDFT data
        break;
    case STEP_DETECT_PEAKS:
        // Find peaks in frequency spectrum
        break;
    case STEP_CALC_FREQUENCIES:
        // Calculate exact peak frequencies
        break;
    case STEP_UPDATE_FILTERS:
        // Update notch filter coefficients
        break;
    }
}
```

### SDFT (Sliding Discrete Fourier Transform)

Unlike FFT which processes a block of samples, SDFT updates incrementally:

```
Window size: 72 samples
Frequency bins: 36 usable
Resolution: ~18.5 Hz per bin at 8kHz
Update rate: ~666 Hz (every 12 PID loops)
```

### Configuration

| Parameter | Description |
|-----------|-------------|
| `dyn_notch_count` | Number of notches per axis (1-4) |
| `dyn_notch_q` | Q factor for notches |
| `dyn_notch_min_hz` | Minimum tracking frequency |
| `dyn_notch_max_hz` | Maximum tracking frequency |

---

## Filter Type Implementations

**File:** `src/main/common/filter.c`

### PT1 Filter (First-Order Lowpass)

```c
// filter.c:47 - Gain calculation
float pt1FilterGain(float f_cut, float dT)
{
    float omega = 2.0f * M_PIf * f_cut * dT;
    return omega / (omega + 1.0f);
}

// filter.c:76 - Application
float pt1FilterApply(pt1Filter_t *filter, float input)
{
    filter->state = filter->state + filter->k * (input - filter->state);
    return filter->state;
}
```

Transfer function: `H(s) = 1 / (1 + s/ωc)`

### PT2 Filter (Second-Order Lowpass)

```c
// filter.c:84 - Gain with Butterworth correction
float pt2FilterGain(float f_cut, float dT)
{
    const float order = 2.0f;
    const float orderCutoffCorrection = 1.0f / sqrtf(powf(2, 1.0f / order) - 1);
    return pt1FilterGain(f_cut * orderCutoffCorrection, dT);
}

// filter.c:114 - Two cascaded integrators
float pt2FilterApply(pt2Filter_t *filter, float input)
{
    filter->state1 = filter->state1 + filter->k * (input - filter->state1);
    filter->state  = filter->state  + filter->k * (filter->state1 - filter->state);
    return filter->state;
}
```

### PT3 Filter (Third-Order Lowpass)

```c
// filter.c:123 - Gain with correction factor
float pt3FilterGain(float f_cut, float dT)
{
    const float order = 3.0f;
    const float orderCutoffCorrection = 1.0f / sqrtf(powf(2, 1.0f / order) - 1);
    return pt1FilterGain(f_cut * orderCutoffCorrection, dT);
}

// filter.c:154 - Three cascaded integrators
float pt3FilterApply(pt3Filter_t *filter, float input)
{
    filter->state1 = filter->state1 + filter->k * (input - filter->state1);
    filter->state2 = filter->state2 + filter->k * (filter->state1 - filter->state2);
    filter->state  = filter->state  + filter->k * (filter->state2 - filter->state);
    return filter->state;
}
```

### Biquad Filter (IIR Second-Order)

```c
// filter.c:186 - Coefficient calculation for lowpass
void biquadFilterInitLPF(biquadFilter_t *filter, float filterFreq, uint32_t looptime)
{
    const float omega = 2.0f * M_PIf * filterFreq * looptime * 0.000001f;
    const float sn = sin_approx(omega);
    const float cs = cos_approx(omega);
    const float alpha = sn / (2.0f * Q_BUTTERWORTH);  // Q = 1/sqrt(2)

    float a0 = 1 + alpha;
    filter->b0 = (1 - cs) * 0.5f / a0;
    filter->b1 = (1 - cs) / a0;
    filter->b2 = filter->b0;
    filter->a1 = (-2 * cs) / a0;
    filter->a2 = (1 - alpha) / a0;
}

// filter.c:239 - Direct Form 1 (better for dynamic coefficient changes)
float biquadFilterApplyDF1(biquadFilter_t *filter, float input)
{
    float result = filter->b0 * input
                 + filter->b1 * filter->x1
                 + filter->b2 * filter->x2
                 - filter->a1 * filter->y1
                 - filter->a2 * filter->y2;

    filter->x2 = filter->x1;
    filter->x1 = input;
    filter->y2 = filter->y1;
    filter->y1 = result;

    return result;
}

// filter.c:266 - Direct Form 2 (less memory, but sensitive to coefficient changes)
float biquadFilterApply(biquadFilter_t *filter, float input)
{
    const float result = filter->b0 * input + filter->x1;
    filter->x1 = filter->b1 * input - filter->a1 * result + filter->x2;
    filter->x2 = filter->b2 * input - filter->a2 * result;
    return result;
}
```

### Biquad Notch Filter

```c
// filter.c:204 - Notch coefficient calculation
case FILTER_NOTCH:
    filter->b0 = 1;
    filter->b1 = -2 * cs;
    filter->b2 = 1;
    filter->a1 = -2 * cs;
    filter->a2 = 1 - alpha;
    break;
```

---

## Dynamic Lowpass Cutoff

**File:** `src/main/sensors/gyro.c:581-612`

The lowpass cutoff frequency can adjust based on throttle position.

```c
void dynLpfGyroUpdate(float throttle)
{
    if (gyro.dynLpfFilter != DYN_LPF_NONE) {
        float cutoffFreq;

        if (gyro.dynLpfCurveExpo > 0) {
            // Exponential curve
            cutoffFreq = dynLpfCutoffFreq(throttle,
                                         gyro.dynLpfMin,
                                         gyro.dynLpfMax,
                                         gyro.dynLpfCurveExpo);
        } else {
            // Linear scaling
            cutoffFreq = fmaxf(throttle * gyro.dynLpfMax, gyro.dynLpfMin);
        }

        // Update filter coefficients
        switch (gyro.dynLpfFilter) {
        case DYN_LPF_PT1:
            pt1FilterUpdateCutoff(&filter, pt1FilterGain(cutoffFreq, dT));
            break;
        case DYN_LPF_BIQUAD:
            biquadFilterUpdateLPF(&filter, cutoffFreq, looptime);
            break;
        case DYN_LPF_PT2:
            pt2FilterUpdateCutoff(&filter, pt2FilterGain(cutoffFreq, dT));
            break;
        case DYN_LPF_PT3:
            pt3FilterUpdateCutoff(&filter, pt3FilterGain(cutoffFreq, dT));
            break;
        }
    }
}
```

### Why Dynamic Cutoff?

At low throttle:
- Motors spin slower, produce lower frequency vibrations
- Lower cutoff removes more noise
- More phase lag is acceptable (not doing aggressive maneuvers)

At high throttle:
- Motors spin faster, produce higher frequency vibrations
- Higher cutoff needed to pass control signals
- Less phase lag for responsive control

### Called From Mixer

**File:** `src/main/flight/mixer.c:545`

```c
// Update at reduced rate to avoid jitter
if (cmpTimeUs(currentTimeUs, lastDynLpfUpdateUs) >= DYN_LPF_THROTTLE_UPDATE_DELAY_US) {
    const int quantizedThrottle = lrintf(throttle * DYN_LPF_THROTTLE_STEPS);
    if (quantizedThrottle != dynLpfPreviousQuantizedThrottle) {
        dynLpfGyroUpdate((float)quantizedThrottle / DYN_LPF_THROTTLE_STEPS);
        dynLpfPreviousQuantizedThrottle = quantizedThrottle;
    }
    lastDynLpfUpdateUs = currentTimeUs;
}
```

---

## Filter Comparison

| Filter | Order | Rolloff | Phase Lag | CPU Cost | Best For |
|--------|-------|---------|-----------|----------|----------|
| PT1 | 1st | -20 dB/decade | Lowest | Lowest | Light filtering, fast response |
| PT2 | 2nd | -40 dB/decade | Low | Low | Moderate filtering |
| PT3 | 3rd | -60 dB/decade | Medium | Medium | Heavy filtering, smooth signal |
| Biquad | 2nd | -40 dB/decade | Low | Medium | Dynamic cutoff, sharper rolloff |
| Notch | 2nd | Band-reject | At center freq | Medium | Remove specific frequency |

### Phase Lag vs Noise Rejection Trade-off

```
More Filtering (lower cutoff, higher order)
    ↓
More noise removed
More phase lag (delayed response)
    ↓
Potentially slower/less responsive feel

Less Filtering (higher cutoff, lower order)
    ↓
Less noise removed
Less phase lag
    ↓
More responsive but possibly noisier motors
```

---

## Timing

### Execution Time Breakdown

| Stage | Duration | Notes |
|-------|----------|-------|
| Downsampling | ~0.5 µs | Simple division or already filtered |
| RPM Filter | ~5-10 µs | 4 motors × 3 harmonics = 12 biquads per axis |
| Static Notch 1 | ~1 µs | Single biquad |
| Static Notch 2 | ~1 µs | Single biquad |
| Primary Lowpass | ~1 µs | PT1/PT2/PT3/Biquad |
| Dynamic Notch | ~4 µs | Up to 4 biquads per axis |
| **Total (all stages)** | **~15-25 µs** | Varies with enabled features |

### Comparison with Other Tasks

| Task | Duration | Notes |
|------|----------|-------|
| TASK_GYRO | ~5-10 µs | SPI read + processing |
| TASK_FILTER | ~15-25 µs | Full filter chain |
| TASK_PID | ~20-30 µs | PID + D-term filters |
| **Total Realtime** | **~40-65 µs** | Out of 125 µs budget |

---

## Complete Filter Implementation

**File:** `src/main/sensors/gyro_filter_impl.c:23-87`

```c
static FAST_CODE void GYRO_FILTER_FUNCTION_NAME(void)
{
    for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {
        // Debug: raw sensor value
        GYRO_FILTER_DEBUG_SET(DEBUG_GYRO_RAW, axis, gyro.rawSensorDev->gyroADCRaw[axis]);

        // Stage 1: Downsample
        float gyroADCf = 0;
        if (gyro.downsampleFilterEnabled) {
            gyroADCf = gyro.sampleSum[axis];
        } else {
            if (gyro.sampleCount) {
                gyroADCf = gyro.sampleSum[axis] / gyro.sampleCount;
            }
            gyro.sampleSum[axis] = 0;
        }

        // Debug: post-downsample
        GYRO_FILTER_AXIS_DEBUG_SET(axis, DEBUG_GYRO_SAMPLE, 1, lrintf(gyroADCf));

        // Stage 2: RPM Filter
#ifdef USE_RPM_FILTER
        gyroADCf = rpmFilterApply(axis, gyroADCf);
#endif

        // Debug: post-RPM filter
        GYRO_FILTER_AXIS_DEBUG_SET(axis, DEBUG_GYRO_SAMPLE, 2, lrintf(gyroADCf));

        // Stage 3 & 4: Static notch filters
        gyroADCf = gyro.notchFilter1ApplyFn((filter_t *)&gyro.notchFilter1[axis], gyroADCf);
        gyroADCf = gyro.notchFilter2ApplyFn((filter_t *)&gyro.notchFilter2[axis], gyroADCf);

        // Stage 5: Primary lowpass
        gyroADCf = gyro.lowpassFilterApplyFn((filter_t *)&gyro.lowpassFilter[axis], gyroADCf);

        // Debug: post-static filters
        GYRO_FILTER_AXIS_DEBUG_SET(axis, DEBUG_GYRO_SAMPLE, 3, lrintf(gyroADCf));

        // Stage 6: Dynamic notch filter
#ifdef USE_DYN_NOTCH_FILTER
        if (isDynNotchActive()) {
            GYRO_FILTER_DEBUG_SET(DEBUG_FFT, 0, lrintf(gyroADCf));

            dynNotchPush(axis, gyroADCf);
            gyroADCf = dynNotchFilter(axis, gyroADCf);

            GYRO_FILTER_DEBUG_SET(DEBUG_FFT, 1, lrintf(gyroADCf));
        }
#endif

        // Debug: final filtered value
        GYRO_FILTER_DEBUG_SET(DEBUG_GYRO_FILTERED, axis, lrintf(gyroADCf));

        // Final output
        gyro.gyroADCf[axis] = gyroADCf;
    }

    // Reset sample count for next TASK_GYRO cycle
    gyro.sampleCount = 0;
}
```

---

## Source File Reference

| Function | File | Lines | Purpose |
|----------|------|-------|---------|
| `taskFiltering` | `fc/core.c` | 1374-1379 | Task entry point |
| `gyroFiltering` | `sensors/gyro.c` | 463-480 | Filtering dispatcher |
| `filterGyro` | `sensors/gyro_filter_impl.c` | 23-87 | Main filter chain |
| `rpmFilterApply` | `flight/rpm_filter.c` | 171-185 | RPM filter application |
| `dynNotchPush` | `flight/dyn_notch_filter.c` | 207 | Feed sample to SDFT |
| `dynNotchFilter` | `flight/dyn_notch_filter.c` | 406-413 | Apply dynamic notches |
| `dynNotchUpdate` | `flight/dyn_notch_filter.c` | 215-350 | Update notch frequencies |
| `pt1FilterApply` | `common/filter.c` | 76-80 | PT1 filter |
| `pt2FilterApply` | `common/filter.c` | 114-119 | PT2 filter |
| `pt3FilterApply` | `common/filter.c` | 154-160 | PT3 filter |
| `biquadFilterApply` | `common/filter.c` | 266-272 | Biquad DF2 |
| `biquadFilterApplyDF1` | `common/filter.c` | 239-253 | Biquad DF1 |
| `dynLpfGyroUpdate` | `sensors/gyro.c` | 581-612 | Dynamic cutoff update |
| `gyroInitFilters` | `sensors/gyro_init.c` | 229-280 | Filter initialization |
| TASK_FILTER definition | `fc/tasks.c` | 373 | Task config |
