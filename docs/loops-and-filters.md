# Betaflight Loops and Filter Pipeline

This document describes the control loop structure and filter application points in Betaflight.

## Table of Contents

- [Task/Loop Hierarchy](#taskloop-hierarchy)
- [Filter Application Points](#filter-application-points)
  - [Gyro Filtering Pipeline](#1-gyro-filtering-pipeline)
  - [D-Term Filtering Pipeline](#2-d-term-filtering-pipeline)
  - [RC Smoothing Pipeline](#3-rc-smoothing-pipeline)
  - [Feedforward Pipeline](#4-feedforward-pipeline)
- [Summary Table](#summary-table-what-filter-goes-where)
- [Filter Type Selection](#filter-type-selection)
- [Source File Reference](#source-file-reference)

---

## Task/Loop Hierarchy

Betaflight uses a scheduler with three realtime tasks that run at the gyro loop rate (typically 8kHz):

```
┌─────────────────────────────────────────────────────────────────────┐
│  TASK_GYRO (8kHz)       taskGyroSample()                            │
│  └── gyroUpdate()       Read raw gyro data, accumulate samples      │
├─────────────────────────────────────────────────────────────────────┤
│  TASK_FILTER (8kHz)     taskFiltering()                             │
│  └── gyroFiltering()    Apply all gyro filters                      │
├─────────────────────────────────────────────────────────────────────┤
│  TASK_PID (8kHz)        taskMainPidLoop()                           │
│  ├── subTaskRcCommand() Process RC input                            │
│  ├── subTaskPidController()  PID calculations + D-term filtering    │
│  ├── subTaskMotorUpdate()    Motor mixing + output                  │
│  └── subTaskPidSubprocesses() Blackbox, mag hold                    │
└─────────────────────────────────────────────────────────────────────┘
```

### Supporting Tasks (Lower Frequency)

| Task | Frequency | Purpose |
|------|-----------|---------|
| `TASK_ACCEL` | 1kHz | Read accelerometer |
| `TASK_ATTITUDE` | 100Hz | IMU sensor fusion (Mahony AHRS) |
| `TASK_RX` | ~33Hz (event-driven) | Receive RC data |
| `TASK_BARO` | 40Hz | Read barometer |
| `TASK_COMPASS` | 40Hz | Read magnetometer |
| `TASK_GPS` | 100Hz | Process GPS data |

### Loop Timing

The three realtime tasks are synchronized:

1. **TASK_GYRO** runs first, reads raw sensor data
2. **TASK_FILTER** runs when gyro data is ready (`gyroFilterReady()`)
3. **TASK_PID** runs after filtering (`pidLoopReady()`)

This is controlled by `pidUpdateCounter` and `activePidLoopDenom` in `core.c:1347-1372`.

---

## Filter Application Points

### 1. Gyro Filtering Pipeline

**File:** `src/main/sensors/gyro_filter_impl.c`

Applied in `TASK_FILTER` to raw gyro signal **before** PID loop:

```
Raw Gyro ADC
    │
    ▼
┌─────────────────────────┐
│ 1. Downsampling         │  PT1 or simple average (if oversampling)
└─────────────────────────┘
    │
    ▼
┌─────────────────────────┐
│ 2. RPM Filter           │  Notches at motor RPM harmonics
│    (if enabled)         │  Requires bidirectional DShot
└─────────────────────────┘
    │
    ▼
┌─────────────────────────┐
│ 3. Static Notch 1       │  Fixed frequency notch (optional)
│ 4. Static Notch 2       │  Fixed frequency notch (optional)
└─────────────────────────┘
    │
    ▼
┌─────────────────────────┐
│ 5. Gyro Lowpass 1       │  PT1, PT2, PT3, or Biquad
│    (dynamic cutoff)     │  Default: 75-150Hz dynamic
└─────────────────────────┘
    │
    ▼
┌─────────────────────────┐
│ 6. Dynamic Notch        │  SDFT-based peak tracking
│    (if enabled)         │  1-4 peaks per axis, 100-600Hz range
└─────────────────────────┘
    │
    ▼
gyro.gyroADCf[axis]  →  Used by PID for P-term and I-term
```

#### Code Reference

```c
// gyro_filter_impl.c lines 23-87
gyroADCf = gyro.sampleSum[axis] / gyro.sampleCount;  // Downsampling
gyroADCf = rpmFilterApply(axis, gyroADCf);           // RPM filter
gyroADCf = gyro.notchFilter1ApplyFn(..., gyroADCf);  // Static notch 1
gyroADCf = gyro.notchFilter2ApplyFn(..., gyroADCf);  // Static notch 2
gyroADCf = gyro.lowpassFilterApplyFn(..., gyroADCf); // Primary lowpass
gyroADCf = dynNotchFilter(axis, gyroADCf);           // Dynamic notch
gyro.gyroADCf[axis] = gyroADCf;                      // Final output
```

---

### 2. D-Term Filtering Pipeline

**File:** `src/main/flight/pid.c:1184-1198`

Applied in `subTaskPidController()` to the **same** filtered gyro signal, but with **additional** filtering specifically for the D-term:

```
gyro.gyroADCf[axis]  (already filtered by gyro pipeline)
    │
    ▼
┌─────────────────────────┐
│ 1. D-term Notch         │  Fixed frequency notch (optional)
│    dtermNotchApplyFn    │
└─────────────────────────┘
    │
    ▼
┌─────────────────────────┐
│ 2. D-term Lowpass 1     │  PT1, PT2, PT3, or Biquad
│    dtermLowpassApplyFn  │  Default: 75-150Hz dynamic
└─────────────────────────┘
    │
    ▼
┌─────────────────────────┐
│ 3. D-term Lowpass 2     │  PT1 or Biquad
│    dtermLowpass2ApplyFn │  Default: 150Hz static
└─────────────────────────┘
    │
    ▼
gyroRateDterm[axis]  →  Used for D-term derivative calculation
```

#### Code Reference

```c
// pid.c lines 1184-1198
float gyroRateDterm[XYZ_AXIS_COUNT];
for (int axis = FD_ROLL; axis <= FD_YAW; ++axis) {
    gyroRateDterm[axis] = gyro.gyroADCf[axis];
    gyroRateDterm[axis] = pidRuntime.dtermNotchApplyFn(..., gyroRateDterm[axis]);
    gyroRateDterm[axis] = pidRuntime.dtermLowpassApplyFn(..., gyroRateDterm[axis]);
    gyroRateDterm[axis] = pidRuntime.dtermLowpass2ApplyFn(..., gyroRateDterm[axis]);
}
```

#### Why Separate D-Term Filtering?

The D-term calculates the derivative of gyro rate, which amplifies high-frequency noise. Additional filtering is applied to D-term specifically because:

1. Derivative operation amplifies noise by frequency
2. D-term noise causes motor heat and reduces efficiency
3. P and I terms are less sensitive to high-frequency noise

---

### 3. RC Smoothing Pipeline

**File:** `src/main/fc/rc.c`

Applied in `subTaskRcCommand()` via `processRcCommand()`:

```
RC Input (from receiver, discrete packets at 50-500Hz)
    │
    ▼
┌─────────────────────────┐
│ Setpoint Filter         │  PT3 filter per channel
│ filterSetpoint[4]       │  Roll, Pitch, Yaw, Throttle
└─────────────────────────┘
    │
    ▼
┌─────────────────────────┐
│ RC Deflection Filter    │  PT3 filter
│ filterRcDeflection[2]   │  Roll, Pitch only (for feedforward)
└─────────────────────────┘
    │
    ▼
┌─────────────────────────┐
│ Feedforward Filter      │  PT3 filter per axis
│ filterFeedforward[3]    │  Roll, Pitch, Yaw
└─────────────────────────┘
```

#### Filter Structure

```c
// rc_controls.h lines 88-103
typedef struct rcSmoothingFilter_s {
    pt3Filter_t filterSetpoint[PRIMARY_CHANNEL_COUNT];
    pt3Filter_t filterRcDeflection[RP_AXIS_COUNT];
    pt3Filter_t filterFeedforward[XYZ_AXIS_COUNT];

    uint8_t setpointCutoffSetting;
    uint8_t throttleCutoffSetting;

    uint16_t setpointCutoffFrequency;
    uint16_t throttleCutoffFrequency;

    float autoSmoothnessFactorSetpoint;
    float autoSmoothnessFactorThrottle;
} rcSmoothingFilter_t;
```

#### Cutoff Calculation

- **Auto mode**: Cutoff = ~3× RX packet rate (e.g., 150Hz for 50Hz RX)
- **Manual mode**: User-specified fixed cutoff
- **Minimum**: 15Hz to prevent over-smoothing

---

### 4. Feedforward Pipeline

**File:** `src/main/fc/rc.c:429-539`

Applied after RC smoothing to calculate stick velocity for feedforward:

```
Setpoint Delta (change per RX packet)
    │
    ▼
┌─────────────────────────┐
│ Jitter Attenuation      │  Reduces FF on small stick movements
└─────────────────────────┘
    │
    ▼
┌─────────────────────────┐
│ Speed PT1 Filter        │  Smooths setpoint rate of change
│ filterSetpointSpeed     │  Cutoff from feedforwardSmoothFactor
└─────────────────────────┘
    │
    ▼
┌─────────────────────────┐
│ Averaging (optional)    │  2/3/4 point moving average
└─────────────────────────┘
    │
    ▼
pidSetpointDelta  →  Used for F-term (feedforward)
```

#### Code Reference

```c
// rc.c lines 443-496
float setpointSpeed = (setpoint - prevSetpoint[axis]) / rxInterval;

// Jitter attenuation
float jitterAttenuator = ((rcCommandDelta + prevRcCommandDelta) * 0.5f + 1.0f)
                         * pidRuntime.feedforwardJitterFactorInv;
jitterAttenuator = MIN(jitterAttenuator, 1.0f);

// Smoothing
setpointSpeed = pt1FilterApply(&feedforwardData.filterSetpointSpeed[axis], setpointSpeed);
```

---

## Summary Table: What Filter Goes Where

| Signal Path | Filter Type | Default Setting | Purpose |
|-------------|-------------|-----------------|---------|
| **Gyro → P/I** | | | |
| | RPM notches | Off (requires bidir DShot) | Remove motor noise at source |
| | Static notch 1 | Off | Remove known resonance |
| | Static notch 2 | Off | Remove known resonance |
| | Lowpass 1 (dynamic) | 75-150Hz | Remove high-freq noise |
| | Dynamic notch | On, 100-600Hz | Track & remove frame resonances |
| **Gyro → D** | | | |
| | All gyro filters above | (inherited) | Base filtering |
| | D-term notch | Off | Extra notch for D |
| | D-term LPF1 (dynamic) | 75-150Hz | Primary D smoothing |
| | D-term LPF2 (static) | 150Hz | Secondary D smoothing |
| **RC → Setpoint** | | | |
| | PT3 smoothing | Auto (~3× RX rate) | Smooth discrete RX packets |
| **RC → Feedforward** | | | |
| | PT3 + PT1 | Auto | Smooth stick velocity |
| | Averaging | Off | Optional extra smoothing |

---

## Filter Type Selection

### Available Filter Types

| Filter | Order | Rolloff | Phase Lag | CPU Cost |
|--------|-------|---------|-----------|----------|
| PT1 | 1st | -20dB/decade | Low | Lowest |
| PT2 | 2nd | -40dB/decade | Medium | Low |
| PT3 | 3rd | -60dB/decade | Higher | Medium |
| Biquad | 2nd | -40dB/decade | Medium | Medium |
| Notch | 2nd | Band-reject | Varies | Medium |

### When to Use Each Type

| Filter Type | Best For |
|-------------|----------|
| **PT1** | Light filtering, minimal latency, fast response |
| **PT2** | Moderate filtering, good balance |
| **PT3** | Heavy smoothing (RC input), high noise rejection |
| **Biquad** | Dynamic cutoff changes, sharper rolloff than PT2 |
| **Notch** | Removing specific frequency (motor noise, frame resonance) |

### Dynamic vs Static Filters

**Dynamic filters** adjust their cutoff frequency based on:
- Throttle position (higher throttle = higher cutoff)
- Detected noise frequency (dynamic notch)
- Motor RPM (RPM filter)

**Static filters** have fixed cutoff frequency set at initialization.

---

## Data Flow Diagram

```
                    ┌─────────────┐
                    │  Gyro ADC   │
                    └──────┬──────┘
                           │
              ┌────────────┴────────────┐
              │     GYRO FILTERING      │
              │  (gyro_filter_impl.c)   │
              │                         │
              │  • Downsampling         │
              │  • RPM Filter           │
              │  • Static Notches       │
              │  • Gyro Lowpass         │
              │  • Dynamic Notch        │
              └────────────┬────────────┘
                           │
                    gyro.gyroADCf
                           │
         ┌─────────────────┼─────────────────┐
         │                 │                 │
         ▼                 ▼                 ▼
    ┌─────────┐      ┌──────────┐     ┌───────────┐
    │ P-term  │      │  I-term  │     │  D-term   │
    │         │      │          │     │ FILTERING │
    │ Kp × e  │      │ Ki × ∫e  │     │           │
    └────┬────┘      └────┬─────┘     │ • Notch   │
         │                │           │ • LPF1    │
         │                │           │ • LPF2    │
         │                │           └─────┬─────┘
         │                │                 │
         │                │           Kd × de/dt
         │                │                 │
         └────────────────┼─────────────────┘
                          │
                          ▼
                    ┌───────────┐
                    │  + F-term │◄──── Feedforward from RC
                    └─────┬─────┘
                          │
                    PID Output
                          │
                          ▼
                    ┌───────────┐
                    │   Mixer   │
                    └─────┬─────┘
                          │
                          ▼
                    Motor Commands
```

---

## Source File Reference

| File | Content |
|------|---------|
| `src/main/fc/core.c:1347-1379` | Task functions: `taskGyroSample`, `taskFiltering`, `taskMainPidLoop` |
| `src/main/fc/core.c:1383-1404` | Main PID loop structure |
| `src/main/fc/tasks.c:372-374` | Task definitions (GYRO, FILTER, PID) |
| `src/main/sensors/gyro_filter_impl.c` | Gyro filter pipeline implementation |
| `src/main/sensors/gyro.c:600-615` | Dynamic gyro lowpass update |
| `src/main/flight/pid.c:1184-1198` | D-term filter application |
| `src/main/flight/pid.c:1596-1617` | Dynamic D-term lowpass update |
| `src/main/flight/pid_init.c` | Filter initialization |
| `src/main/fc/rc.c:343-426` | RC smoothing filter setup |
| `src/main/fc/rc.c:429-539` | Feedforward calculation |
| `src/main/fc/rc_controls.h:88-103` | RC smoothing filter structure |
| `src/main/flight/dyn_notch_filter.c` | Dynamic notch filter |
| `src/main/flight/rpm_filter.c` | RPM-based motor notch filter |
| `src/main/common/filter.c` | All filter implementations (PT1, PT2, PT3, Biquad) |
