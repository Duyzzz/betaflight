# TASK_PID Execution

This document describes the complete execution flow of TASK_PID, the core flight control loop that transforms RC input and gyro data into motor commands.

## Table of Contents

- [Overview](#overview)
- [Data Flow Diagram](#data-flow-diagram)
- [Entry Point](#entry-point)
- [Subtask 1: RC Command Processing](#subtask-1-rc-command-processing)
- [Subtask 2: PID Controller](#subtask-2-pid-controller)
  - [Setpoint Calculation](#setpoint-calculation)
  - [Error Calculation](#error-calculation)
  - [P-Term with TPA](#p-term-with-tpa)
  - [I-Term with Anti-Windup](#i-term-with-anti-windup)
  - [D-Term with Filtering](#d-term-with-filtering)
  - [Feedforward](#feedforward)
  - [PID Sum](#pid-sum)
- [Subtask 3: Motor Update](#subtask-3-motor-update)
- [Scaling Factors](#scaling-factors)
- [Special Modes](#special-modes)
- [Timing](#timing)
- [Source File Reference](#source-file-reference)

---

## Overview

TASK_PID is the heart of flight control, running at 4-8kHz. It:

1. Processes RC stick input into desired rotation rates (setpoint)
2. Calculates PID error from setpoint vs actual gyro rate
3. Computes P, I, D, and Feedforward terms
4. Mixes PID outputs into individual motor commands
5. Writes motor values to ESCs

---

## Data Flow Diagram

```
┌─────────────────────────────────────────────────────────────────────┐
│  INPUTS                                                             │
│  - gyro.gyroADCf[] (filtered gyro from TASK_FILTER)                │
│  - rcCommand[] (RC stick positions from receiver)                   │
└───────────────────────────┬─────────────────────────────────────────┘
                            │
                            ▼ subTaskRcCommand()
┌─────────────────────────────────────────────────────────────────────┐
│  RC PROCESSING                                                      │
│                                                                     │
│  rcCommand[ROLL/PITCH/YAW] → Rate curves → setpointRate[axis]      │
│  Apply RC smoothing (PT3 filters)                                   │
│  Calculate feedforward from setpoint rate of change                │
└───────────────────────────┬─────────────────────────────────────────┘
                            │
                            ▼ subTaskPidController()
┌─────────────────────────────────────────────────────────────────────┐
│  PID CONTROLLER (per axis: ROLL, PITCH, YAW)                       │
│                                                                     │
│  ┌─────────────────────────────────────────────────────────────┐   │
│  │ SETPOINT                                                     │   │
│  │ setpoint = getSetpointRate(axis)                            │   │
│  │ (modified by Angle/Horizon mode if active)                  │   │
│  └──────────────────────────┬──────────────────────────────────┘   │
│                             │                                       │
│                             ▼                                       │
│  ┌─────────────────────────────────────────────────────────────┐   │
│  │ ERROR                                                        │   │
│  │ error = setpoint - gyro.gyroADCf[axis]                      │   │
│  └──────────────────────────┬──────────────────────────────────┘   │
│                             │                                       │
│         ┌───────────────────┼───────────────────┐                  │
│         ▼                   ▼                   ▼                  │
│  ┌─────────────┐    ┌─────────────┐    ┌─────────────────┐        │
│  │   P-TERM    │    │   I-TERM    │    │     D-TERM      │        │
│  │             │    │             │    │                 │        │
│  │ Kp × error  │    │ Ki × ∫error │    │ Kd × d(gyro)/dt │        │
│  │ × TPA       │    │ × dT        │    │ × TPA           │        │
│  │             │    │             │    │                 │        │
│  │             │    │ Anti-windup │    │ 3-stage filter: │        │
│  │             │    │ iTerm relax │    │ - Notch         │        │
│  │             │    │             │    │ - LPF1          │        │
│  │             │    │             │    │ - LPF2          │        │
│  └──────┬──────┘    └──────┬──────┘    └────────┬────────┘        │
│         │                  │                    │                  │
│         └──────────────────┼────────────────────┘                  │
│                            │                                       │
│                            ▼                                       │
│  ┌─────────────────────────────────────────────────────────────┐   │
│  │ + FEEDFORWARD                                                │   │
│  │ F = Kf × d(setpoint)/dt                                     │   │
│  └──────────────────────────┬──────────────────────────────────┘   │
│                             │                                       │
│                             ▼                                       │
│  ┌─────────────────────────────────────────────────────────────┐   │
│  │ PID SUM                                                      │   │
│  │ pidData[axis].Sum = P + I + D + F                           │   │
│  │ Constrain to ±500 (roll/pitch) or ±400 (yaw)               │   │
│  └─────────────────────────────────────────────────────────────┘   │
│                                                                     │
└───────────────────────────┬─────────────────────────────────────────┘
                            │
                            ▼ subTaskMotorUpdate()
┌─────────────────────────────────────────────────────────────────────┐
│  MOTOR MIXING                                                       │
│                                                                     │
│  For each motor i:                                                 │
│    motor[i] = throttle                                             │
│             + pidData[ROLL].Sum  × mixer[i].roll                   │
│             + pidData[PITCH].Sum × mixer[i].pitch                  │
│             + pidData[YAW].Sum   × mixer[i].yaw                    │
│                                                                     │
│  Apply: Airmode, dynamic idle, voltage compensation                │
│  Constrain to [motorOutputLow, motorOutputHigh]                    │
└───────────────────────────┬─────────────────────────────────────────┘
                            │
                            ▼ writeMotors()
┌─────────────────────────────────────────────────────────────────────┐
│  OUTPUT: DShot/OneShot/PWM commands to ESCs                        │
└─────────────────────────────────────────────────────────────────────┘
```

---

## Entry Point

**File:** `src/main/fc/core.c:1383-1404`

```c
FAST_CODE void taskMainPidLoop(timeUs_t currentTimeUs)
{
    // Debug timing
    DEBUG_SET(DEBUG_PIDLOOP, 0, micros() - currentTimeUs);

    subTaskRcCommand(currentTimeUs);       // 1. RC input → setpoint
    subTaskPidController(currentTimeUs);   // 2. PID calculation
    subTaskMotorUpdate(currentTimeUs);     // 3. Mixing → motor output
    subTaskPidSubprocesses(currentTimeUs); // 4. Blackbox, mag hold

    DEBUG_SET(DEBUG_CYCLETIME, 0, getTaskDeltaTimeUs(TASK_SELF));
}
```

---

## Subtask 1: RC Command Processing

**File:** `src/main/fc/core.c:1324-1345`

```c
static FAST_CODE_NOINLINE void subTaskRcCommand(timeUs_t currentTimeUs)
{
    // Disable yaw during stick arming
    if (isUsingSticksForArming() && rcData[THROTTLE] <= rxConfig()->mincheck) {
        resetYawAxis();
    }

    processRcCommand();  // Main RC processing
}
```

### RC to Setpoint Conversion

**File:** `src/main/fc/rc.c`

```c
void processRcCommand(void)
{
    for (int axis = 0; axis < 3; axis++) {
        // Apply deadband
        float rcCommandf = rcCommand[axis] / 500.0f;

        // Apply rate curve (Betaflight rates, Actual rates, etc.)
        float setpointRate = applyBetaflightRates(axis, rcCommandf);

        // Apply RC smoothing (PT3 filter)
        setpointRate = rcSmoothingApply(axis, setpointRate);

        // Store for PID
        setpointRate[axis] = setpointRate;
    }

    // Calculate feedforward from setpoint change
    calculateFeedforward();
}
```

### Rate Curves

**File:** `src/main/fc/rc.c:186-250`

```c
float applyBetaflightRates(int axis, float rcCommandf)
{
    // Betaflight rate formula:
    // rate = rcCommand * rcRate * (1 + abs(rcCommand)^expo * (superRate - rcRate))

    const float rcRate = currentControlRateProfile->rcRates[axis] / 100.0f;
    const float superRate = currentControlRateProfile->rates[axis] / 100.0f;
    const float expo = currentControlRateProfile->rcExpo[axis] / 100.0f;

    float rcCommandfAbs = fabsf(rcCommandf);
    float expof = rcCommandfAbs * (powf(rcCommandf, 4) * expo + rcCommandfAbs * (1 - expo));

    float rate = rcCommandf * rcRate;
    rate += rcCommandf * rcCommandfAbs * superRate * rcRate;

    return rate * 10.0f;  // Convert to deg/sec (×10 for internal units)
}
```

---

## Subtask 2: PID Controller

**File:** `src/main/flight/pid.c:1113-1552`

### Setpoint Calculation

**File:** `src/main/flight/pid.c:1253-1302`

```c
float currentPidSetpoint = getSetpointRate(axis);

// Angle/Horizon mode: modify setpoint based on attitude error
#ifdef USE_ACC
if (FLIGHT_MODE(ANGLE_MODE) || FLIGHT_MODE(HORIZON_MODE)) {
    currentPidSetpoint = pidLevel(axis, pidProfile, currentPidSetpoint);
}
#endif

// Launch control: override setpoint during launch
#ifdef USE_LAUNCH_CONTROL
if (launchControlActive) {
    currentPidSetpoint = applyLaunchControl(axis, currentPidSetpoint);
}
#endif
```

### Angle Mode (pidLevel)

**File:** `src/main/flight/pid.c:551-634`

```c
float pidLevel(int axis, const pidProfile_t *pidProfile, float currentPidSetpoint)
{
    // Calculate angle error
    float angleTarget = currentPidSetpoint * pidProfile->levelAngleLimit / 500.0f;
    float angleError = angleTarget - attitude.raw[axis];

    // P controller on angle error → generates rate setpoint
    float newSetpoint = angleError * pidRuntime.levelGain;

    // Horizon mode: blend with stick input
    if (FLIGHT_MODE(HORIZON_MODE)) {
        float horizonLevelStrength = calcHorizonLevelStrength();
        newSetpoint = (1 - horizonLevelStrength) * currentPidSetpoint
                    + horizonLevelStrength * newSetpoint;
    }

    return newSetpoint;
}
```

### Error Calculation

**File:** `src/main/flight/pid.c:1311-1316`

```c
// Get current gyro rate (already filtered by TASK_FILTER)
const float gyroRate = gyro.gyroADCf[axis];

// Error = desired rate - actual rate
float errorRate = currentPidSetpoint - gyroRate;
```

### P-Term with TPA

**File:** `src/main/flight/pid.c:1342-1346`

```c
pidData[axis].P = pidRuntime.pidCoefficient[axis].Kp
               * errorRate
               * getTpaFactor(pidProfile, axis, TERM_P);
```

#### TPA (Throttle PID Attenuation)

**File:** `src/main/flight/pid.c:418-475`

Reduces P and D gains at high throttle to prevent oscillations:

```c
float getTpaFactor(const pidProfile_t *pidProfile, int axis, tpaFactorType_e type)
{
    float tpaFactor;

    if (type == TERM_P) {
        tpaFactor = pidRuntime.tpaFactorP;
    } else {
        tpaFactor = pidRuntime.tpaFactorD;
    }

    return tpaFactor;
}

// TPA calculation based on throttle position
// tpaBreakpoint: throttle level where TPA starts (e.g., 65%)
// tpaRate: how much to reduce gain (e.g., 75% means reduce to 25% at full throttle)

void updateTpaFactor(float throttle)
{
    if (throttle > tpaBreakpoint) {
        float tpaRate = (throttle - tpaBreakpoint) / (1.0f - tpaBreakpoint);
        pidRuntime.tpaFactorP = 1.0f - tpaRate * (1.0f - tpaLowAttenuation);
        pidRuntime.tpaFactorD = 1.0f - tpaRate * (1.0f - tpaLowAttenuation);
    } else {
        pidRuntime.tpaFactorP = 1.0f;
        pidRuntime.tpaFactorD = 1.0f;
    }
}
```

### I-Term with Anti-Windup

**File:** `src/main/flight/pid.c:1348-1375`

```c
float Ki = pidRuntime.pidCoefficient[axis].Ki;
float itermErrorRate = errorRate;

// iTerm Relax: reduce I accumulation during fast stick movements
#ifdef USE_ITERM_RELAX
if (pidRuntime.itermRelax) {
    itermErrorRate = applyItermRelax(axis, previousIterm, errorRate,
                                    currentPidSetpoint, gyroRate);
}
#endif

// Accumulate I-term
float iTermChange = (Ki + pidRuntime.itermAccelerator) * pidRuntime.dT * itermErrorRate;

// Anti-windup: constrain to limits
pidData[axis].I = constrainf(previousIterm + iTermChange,
                            -pidRuntime.itermLimit,
                            pidRuntime.itermLimit);
```

#### iTerm Relax

**File:** `src/main/flight/pid.c:882-918`

Prevents I-term windup during aggressive stick movements:

```c
float applyItermRelax(int axis, float currentIterm, float errorRate,
                     float setpoint, float gyroRate)
{
    float setpointLpf = pt1FilterApply(&pidRuntime.windupLpf[axis], setpoint);
    float setpointHpf = fabsf(setpoint - setpointLpf);

    // Reduce error contribution when stick is moving fast
    float itermRelaxFactor = MAX(0.0f, 1.0f - setpointHpf / ITERM_RELAX_SETPOINT_THRESHOLD);

    return errorRate * itermRelaxFactor;
}
```

#### Anti-Gravity

**File:** `src/main/flight/pid.c:1170-1181`

Boosts I-term during throttle changes to maintain attitude:

```c
// Anti-gravity: detect throttle changes
float throttleD = fabsf(throttle - previousThrottle) * pidRuntime.pidFrequency;
pidRuntime.antiGravityThrottleD = pt1FilterApply(&pidRuntime.antiGravityThrottleLpf, throttleD);

// Apply boost to I-term accumulator
pidRuntime.itermAccelerator = pidRuntime.antiGravityThrottleD * pidRuntime.antiGravityGain;
```

### D-Term with Filtering

**File:** `src/main/flight/pid.c:1183-1198, 1377-1454`

D-term has its own 3-stage filter chain, separate from gyro filtering:

```c
// D-term pre-filtering (before main PID loop)
float gyroRateDterm[XYZ_AXIS_COUNT];

for (int axis = FD_ROLL; axis <= FD_YAW; ++axis) {
    // Start with filtered gyro
    gyroRateDterm[axis] = gyro.gyroADCf[axis];

    // Stage 1: D-term Notch filter (optional)
    gyroRateDterm[axis] = pidRuntime.dtermNotchApplyFn(
        (filter_t *)&pidRuntime.dtermNotch[axis],
        gyroRateDterm[axis]);

    // Stage 2: D-term Lowpass 1 (PT1/PT2/PT3/Biquad, can be dynamic)
    gyroRateDterm[axis] = pidRuntime.dtermLowpassApplyFn(
        (filter_t *)&pidRuntime.dtermLowpass[axis],
        gyroRateDterm[axis]);

    // Stage 3: D-term Lowpass 2 (static, typically 150Hz)
    gyroRateDterm[axis] = pidRuntime.dtermLowpass2ApplyFn(
        (filter_t *)&pidRuntime.dtermLowpass2[axis],
        gyroRateDterm[axis]);
}
```

#### D-Term Calculation

```c
// In main PID loop
const float delta = -(gyroRateDterm[axis] - previousGyroRateDterm[axis])
                  * pidRuntime.pidFrequency;

float preTpaD = pidRuntime.pidCoefficient[axis].Kd * delta;

// D-Max: boost D during high stick input (optional)
#ifdef USE_D_MAX
if (pidRuntime.dMaxPercent[axis] > 0) {
    float dMaxBoost = calculateDMaxBoost(axis, setpointDelta, gyroDelta);
    preTpaD *= dMaxBoost;
}
#endif

// Apply TPA
pidData[axis].D = preTpaD * getTpaFactor(pidProfile, axis, TERM_D);

// Save for next iteration
previousGyroRateDterm[axis] = gyroRateDterm[axis];
```

#### Why Separate D-Term Filtering?

| Gyro Filtering | D-Term Filtering |
|----------------|------------------|
| Shared with attitude estimation | Only for D-term |
| Can't be too aggressive | Can be more aggressive |
| Affects P and I indirectly | Only affects D |
| Must preserve signal for IMU | Only needs rate of change |

D-term amplifies noise (derivative), so extra filtering reduces motor heat without affecting P/I response.

### Feedforward

**File:** `src/main/flight/pid.c:1456-1465`

```c
const float feedforwardGain = launchControlActive ? 0.0f
                            : pidRuntime.pidCoefficient[axis].Kf;

pidData[axis].F = feedforwardGain * getFeedforward(axis);
```

#### Feedforward Calculation

**File:** `src/main/fc/rc.c:429-539`

```c
float getFeedforward(int axis)
{
    // Rate of change of setpoint
    float setpointDelta = (currentSetpoint[axis] - previousSetpoint[axis])
                        * pidRuntime.pidFrequency;

    // Jitter reduction
    float jitterAttenuator = calculateJitterAttenuation(setpointDelta);
    setpointDelta *= jitterAttenuator;

    // Smoothing
    setpointDelta = pt1FilterApply(&feedforwardFilter[axis], setpointDelta);

    // Optional averaging (2-4 point)
    if (feedforwardAveraging > 0) {
        setpointDelta = applyFeedforwardAveraging(axis, setpointDelta);
    }

    previousSetpoint[axis] = currentSetpoint[axis];

    return setpointDelta;
}
```

**Why Feedforward?**
- PID reacts to error (after the fact)
- Feedforward anticipates desired motion (proactive)
- Reduces following error during stick movements
- Makes response feel more direct/connected

### PID Sum

**File:** `src/main/flight/pid.c:1514-1551`

```c
// Calculate sum
const float pidSum = pidData[axis].P
                   + pidData[axis].I
                   + pidData[axis].D
                   + pidData[axis].F;

// Apply limit
if (axis == FD_YAW) {
    pidData[axis].Sum = constrainf(pidSum, -PIDSUM_LIMIT_YAW, PIDSUM_LIMIT_YAW);
} else {
    pidData[axis].Sum = constrainf(pidSum, -PIDSUM_LIMIT, PIDSUM_LIMIT);
}

// Zero output if stabilization disabled
if (!pidRuntime.pidStabilisationEnabled || gyroOverflowDetected()) {
    pidData[axis].P = 0;
    pidData[axis].I = 0;
    pidData[axis].D = 0;
    pidData[axis].F = 0;
    pidData[axis].Sum = 0;
}
```

---

## Subtask 3: Motor Update

**File:** `src/main/fc/core.c:1287-1322`

```c
static FAST_CODE void subTaskMotorUpdate(timeUs_t currentTimeUs)
{
    mixTable(currentTimeUs);  // Calculate motor values

#ifdef USE_SERVOS
    if (isMixerUsingServos()) {
        writeServos();
    }
#endif

    writeMotors();  // Output to ESCs
}
```

### Motor Mixing

**File:** `src/main/flight/mixer.c:684+`

```c
void mixTable(timeUs_t currentTimeUs)
{
    // Calculate throttle
    float throttle = (float)rcCommand[THROTTLE] / 1000.0f;

    // Apply throttle limit, boost, etc.
    throttle = applyThrottleLimit(throttle);

    // Mix PID outputs to motors
    for (int i = 0; i < motorCount; i++) {
        float mix = throttle * currentMixer[i].throttle
                  + pidData[FD_ROLL].Sum / PID_MIXER_SCALING * currentMixer[i].roll
                  + pidData[FD_PITCH].Sum / PID_MIXER_SCALING * currentMixer[i].pitch
                  + pidData[FD_YAW].Sum / PID_MIXER_SCALING * currentMixer[i].yaw;

        motor[i] = mix;
    }

    // Airmode: maintain control authority at zero throttle
    if (isAirmodeActivated()) {
        float motorMixRange = getMotorMixRange();
        if (motorMixRange > 1.0f) {
            // Scale down to fit
            for (int i = 0; i < motorCount; i++) {
                motor[i] /= motorMixRange;
            }
        }
        // Shift range to allow negative mix values
        applyMixerAdjustmentLinear(motor, motorMixRange);
    }

    // Constrain to output range
    for (int i = 0; i < motorCount; i++) {
        motor[i] = constrainf(motor[i], motorOutputLow, motorOutputHigh);
    }
}
```

### Mixer Matrix

**File:** `src/main/flight/mixer.c`

```c
typedef struct motorMixer_s {
    float throttle;
    float roll;
    float pitch;
    float yaw;
} motorMixer_t;
```

#### Quad X Configuration

```
         Front
      3       1
       \     /
        \   /
         [+]
        /   \
       /     \
      4       2
         Rear

Motor 1 (Front Right): throttle=1, roll=-1, pitch=+1, yaw=-1
Motor 2 (Rear Right):  throttle=1, roll=-1, pitch=-1, yaw=+1
Motor 3 (Front Left):  throttle=1, roll=+1, pitch=+1, yaw=+1
Motor 4 (Rear Left):   throttle=1, roll=+1, pitch=-1, yaw=-1
```

### Motor Output

**File:** `src/main/drivers/motor.c`

```c
void writeMotors(void)
{
    motorWriteAll(motor);  // Protocol-specific driver
}

// Converts 0.0-1.0 to protocol-specific values:
// - DShot: 48-2047
// - OneShot125: 125-250µs
// - PWM: 1000-2000µs
```

---

## Scaling Factors

**File:** `src/main/flight/pid.h`

```c
#define PTERM_SCALE       0.032029f
#define ITERM_SCALE       0.244381f
#define DTERM_SCALE       0.000529f
#define FEEDFORWARD_SCALE 0.013754f

#define PIDSUM_LIMIT      500
#define PIDSUM_LIMIT_YAW  400

#define PID_MIXER_SCALING 1000.0f
```

### Coefficient Calculation

**File:** `src/main/flight/pid_init.c`

```c
void pidInitConfig(const pidProfile_t *pidProfile)
{
    for (int axis = 0; axis < 3; axis++) {
        pidRuntime.pidCoefficient[axis].Kp = PTERM_SCALE * pidProfile->pid[axis].P;
        pidRuntime.pidCoefficient[axis].Ki = ITERM_SCALE * pidProfile->pid[axis].I;
        pidRuntime.pidCoefficient[axis].Kd = DTERM_SCALE * pidProfile->pid[axis].D;
        pidRuntime.pidCoefficient[axis].Kf = FEEDFORWARD_SCALE * pidProfile->pid[axis].F;
    }

    // Loop time for I-term integration
    pidRuntime.dT = targetPidLooptime * 1e-6f;
    pidRuntime.pidFrequency = 1.0f / pidRuntime.dT;
}
```

### Example Calculation

With default gains (P=45, I=80, D=40, F=120) for Roll:

```
Kp = 0.032029 × 45 = 1.44
Ki = 0.244381 × 80 = 19.55
Kd = 0.000529 × 40 = 0.021
Kf = 0.013754 × 120 = 1.65

At 4kHz (dT = 0.00025s):
  Error of 100 deg/s:
    P-term = 1.44 × 100 = 144
    I-term += 19.55 × 0.00025 × 100 = 0.49 per iteration

  Gyro change of 50 deg/s per loop:
    D-term = 0.021 × 50 × 4000 = 4.2
```

---

## Special Modes

### Crash Recovery

**File:** `src/main/flight/pid.c:636-708`

Detects crashes and modifies PID behavior:

```c
void handleCrashRecovery(void)
{
    if (crashRecoveryModeActive) {
        // Zero I-term
        pidData[axis].I = 0;

        // Modify setpoint to attempt recovery
        // Disable D-term (noise during crash)
    }
}
```

### Yaw Spin Recovery

**File:** `src/main/flight/pid.c:1467-1478`

```c
// Detect uncontrolled yaw spin
if (fabsf(gyro.gyroADCf[FD_YAW]) > yawSpinThreshold) {
    // Zero PID outputs on yaw axis
    pidData[FD_YAW].P = 0;
    pidData[FD_YAW].I = 0;
    pidData[FD_YAW].D = 0;
    pidData[FD_YAW].F = 0;
    pidData[FD_YAW].Sum = 0;
}
```

### Launch Control

**File:** `src/main/flight/pid.c:785-835`

```c
// During launch:
// - Modified P/I gains
// - Special setpoint handling
// - Pitch-up bias for clean launches
```

### Acro Trainer

**File:** `src/main/flight/pid.c:729-782`

```c
// Limits maximum angle during acro mode
// Helps beginners avoid over-rotation
float acroTrainerAngle = fabsf(attitude.raw[axis]);
if (acroTrainerAngle > acroTrainerAngleLimit) {
    // Reduce setpoint to prevent further rotation
}
```

---

## Timing

### Execution Time Breakdown

| Subtask | Duration | Purpose |
|---------|----------|---------|
| subTaskRcCommand | ~2-3 µs | RC processing, rate curves |
| subTaskPidController | ~15-25 µs | PID + D-term filters |
| subTaskMotorUpdate | ~5-10 µs | Mixing + motor write |
| subTaskPidSubprocesses | ~2-5 µs | Blackbox, mag hold |
| **Total TASK_PID** | **~25-45 µs** | |

### Time Budget

At 8kHz (125µs period):

```
Available: 125 µs
TASK_GYRO:   ~5-10 µs
TASK_FILTER: ~15-25 µs
TASK_PID:    ~25-45 µs
─────────────────────
Total:       ~45-80 µs
Remaining:   ~45-80 µs (for other tasks)
```

---

## PID Data Structure

**File:** `src/main/flight/pid.h`

```c
typedef struct pidData_s {
    float P;
    float I;
    float D;
    float F;
    float Sum;
} pidData_t;

extern pidData_t pidData[XYZ_AXIS_COUNT];
```

**File:** `src/main/flight/pid.c`

```c
typedef struct pidRuntime_s {
    // Coefficients
    pidCoefficient_t pidCoefficient[XYZ_AXIS_COUNT];

    // Timing
    float dT;
    float pidFrequency;

    // Limits
    float itermLimit;
    float itermLimitYaw;

    // Filters
    filterApplyFnPtr dtermNotchApplyFn;
    filterApplyFnPtr dtermLowpassApplyFn;
    filterApplyFnPtr dtermLowpass2ApplyFn;
    biquadFilter_t dtermNotch[XYZ_AXIS_COUNT];
    // ...

    // TPA
    float tpaFactorP;
    float tpaFactorD;

    // Anti-gravity
    float antiGravityThrottleD;
    float itermAccelerator;

    // State
    bool pidStabilisationEnabled;
} pidRuntime_t;
```

---

## Source File Reference

| Function | File | Lines | Purpose |
|----------|------|-------|---------|
| `taskMainPidLoop` | `fc/core.c` | 1383-1404 | Task entry point |
| `subTaskRcCommand` | `fc/core.c` | 1324-1345 | RC processing |
| `subTaskPidController` | `fc/core.c` | 1202-1244 | PID wrapper |
| `subTaskMotorUpdate` | `fc/core.c` | 1287-1322 | Motor output |
| `pidController` | `flight/pid.c` | 1113-1552 | Main PID logic |
| `pidLevel` | `flight/pid.c` | 551-634 | Angle/Horizon mode |
| `applyItermRelax` | `flight/pid.c` | 882-918 | I-term anti-windup |
| `getTpaFactor` | `flight/pid.c` | 418-475 | Throttle attenuation |
| `processRcCommand` | `fc/rc.c` | 618+ | RC to setpoint |
| `getFeedforward` | `fc/rc.c` | 429-539 | Feedforward calc |
| `mixTable` | `flight/mixer.c` | 684+ | Motor mixing |
| `writeMotors` | `drivers/motor.c` | - | ESC output |
| `pidInitFilters` | `flight/pid_init.c` | 131-262 | Filter init |
| TASK_PID definition | `fc/tasks.c` | 374 | Task config |
