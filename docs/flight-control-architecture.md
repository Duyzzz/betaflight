# Betaflight Flight Control Architecture

This document describes the control theory implementation in Betaflight, covering PID control, filtering, sensor fusion, and motor mixing.

## Table of Contents

- [Control Loop Architecture](#control-loop-architecture)
- [PID Controller](#pid-controller)
- [Anti-Windup Mechanisms](#anti-windup-mechanisms)
- [Filter Implementations](#filter-implementations)
- [Sensor Fusion (Mahony AHRS)](#sensor-fusion-mahony-ahrs)
- [Feedforward Control](#feedforward-control)
- [Dynamic Filtering](#dynamic-filtering)
- [Motor Mixing](#motor-mixing)
- [Flight Modes](#flight-modes)
- [Key Parameters](#key-parameters)
- [Source File Reference](#source-file-reference)

---

## Control Loop Architecture

Betaflight uses a multi-rate control system with the following hierarchy (typical 8kHz configuration):

| Loop | Frequency | Purpose |
|------|-----------|---------|
| PID Loop | 8kHz | Core P/I/D/F calculations |
| IMU/Attitude | 4kHz | Sensor fusion for attitude estimation |
| Mixer | 8kHz | Convert PID outputs to motor commands |

The main control flow:

```
RC Input → Rate Curves → Setpoint
                            ↓
Gyro → Filters → Error = Setpoint - GyroRate
                            ↓
                    PID Controller
                            ↓
                    Motor Mixer → Motors
```

---

## PID Controller

**Main implementation:** `src/main/flight/pid.c:1113` (`pidController()`)

### Control Law

Betaflight implements a parallel PID with feedforward:

```
Error = Setpoint - GyroRate

P = Kp × Error × TPA_factor
I = I_prev + Ki × Error × dT
D = Kd × -d(GyroRate)/dt
F = Kf × d(Setpoint)/dt

Output = P + I + D + F
```

Key design choices:
- **Derivative on measurement**: D-term uses gyro rate derivative, not error derivative, to avoid derivative kick on setpoint changes
- **Feedforward on setpoint**: Anticipates desired motion from stick movement

### PID Data Structure

```c
typedef struct pidf_s {
    uint8_t P;      // Proportional gain
    uint8_t I;      // Integral gain
    uint8_t D;      // Derivative gain
    uint16_t F;     // Feedforward gain
    uint8_t S;      // S-term (wing-specific)
} pidf_t;
```

### Scaling Factors

Defined in `src/main/flight/pid.h`:

| Constant | Value | Purpose |
|----------|-------|---------|
| `PTERM_SCALE` | 0.032029 | P-term scaling |
| `ITERM_SCALE` | 0.244381 | I-term scaling |
| `DTERM_SCALE` | 0.000529 | D-term scaling |
| `FEEDFORWARD_SCALE` | 0.013754 | Feedforward scaling |
| `PID_MIXER_SCALING` | 1000.0 | PID to motor mix conversion |

### Output Limits

| Axis | Limit |
|------|-------|
| Roll/Pitch | ±500 (`PIDSUM_LIMIT`) |
| Yaw | ±400 (`PIDSUM_LIMIT_YAW`) |

### P-Term

```c
pidData[axis].P = Kp * errorRate * getTpaFactor(axis, TERM_P);
```

- **TPA (Throttle PID Attenuation)**: Reduces P at high throttle to prevent oscillation
- Yaw P-term has additional lowpass filtering

### I-Term

```c
float iTermChange = Ki * dT * itermErrorRate;
pidData[axis].I = constrainf(previousIterm + iTermChange, -itermLimit, itermLimit);
```

- **Anti-Gravity**: Temporarily boosts I-term during throttle changes to maintain attitude (`pid.c:477`)
- Default limit: 80% of `pidSumLimit`

### D-Term

```c
const float delta = -(gyroRateDterm[axis] - previousGyroRateDterm[axis]) * pidFrequency;
float preTpaD = Kd * delta;
```

- Derivative calculated on filtered gyro signal (separate D-term filter chain)
- **D-Max**: Boosts D-term during stick input for sharper response (`pid.c:1417-1439`)

---

## Anti-Windup Mechanisms

### 1. Static I-Term Limit

```c
pidData[axis].I = constrainf(iTerm, -itermLimit, itermLimit);
```

Default: 80% of pidSumLimit

### 2. iTerm Relax (`pid.c:882-919`)

Reduces I-term accumulation during rapid stick movement:

- **Setpoint Mode**: Triggered when setpoint rate > 40 deg/sec
- **Gyro Mode**: Replaces iTerm error with gyro-based error
- Prevents I-term buildup during aggressive maneuvers

### 3. Absolute Control (`pid.c:843-879`)

Constrains I-term based on maintained gyro-setpoint tracking:

```c
// Uses low-pass filtered setpoint for deadband
if (fabsf(setpointLpf - gyroRate) < threshold) {
    // Allow normal iTerm accumulation
} else {
    // Constrain iTerm
}
```

### 4. Crash Recovery (`pid.c:636-676`)

- Disables I-term accumulation during detected crashes
- Uses rate of change and magnitude thresholds
- Prevents motors from spooling up after a crash

---

## Filter Implementations

**Main filter library:** `src/main/common/filter.c`

### Filter Types

#### PT1 (First-Order Lowpass)

```c
// Gain calculation
k = omega / (omega + 1)  // where omega = 2*PI*f_cut*dT

// Difference equation
state = state + k * (input - state)
```

Used for: Anti-gravity throttle, P-term yaw lowpass, acceleration limits

#### PT2 (Second-Order Lowpass)

Cascade of two PT1 filters with cutoff correction factor 1.553774.

Used for: D-Max range detection, anti-gravity smoothing

#### PT3 (Third-Order Lowpass)

Cascade of three PT1 filters with correction factor 1.961459.

Used for: RC smoothing of setpoint/feedforward, attitude filtering

#### Biquad (Second-Order IIR)

Standard biquad with Direct Form 1 (dynamic) and Direct Form 2 (static) implementations.

**Butterworth Lowpass**: Q = 1/√2

**Notch Filter**:
```c
Q = f_center * f_cutoff / (f_center² - f_cutoff²)
```

### Gyro Filter Pipeline

**Implementation:** `src/main/sensors/gyro_filter_impl.c`

Order of filters applied to raw gyro signal:

1. **Downsampling** (PT1-based or simple average)
2. **RPM Filter** (motor harmonic notches, if enabled)
3. **Static Notch Filters** (notch1, notch2)
4. **Primary Lowpass** (PT1 or biquad, 75-150Hz typical)
5. **Dynamic Notch Filter** (if enabled)

### D-Term Filter Pipeline

Separate from gyro filtering to allow more aggressive noise reduction:

```c
gyroRateDterm[axis] = dtermNotchApplyFn(...);    // Optional notch
gyroRateDterm[axis] = dtermLowpassApplyFn(...);  // Primary LPF
gyroRateDterm[axis] = dtermLowpass2ApplyFn(...); // Secondary LPF
```

### Default Filter Frequencies

| Filter | Frequency |
|--------|-----------|
| Gyro Primary LPF | 75-150Hz (dynamic) |
| Gyro Secondary LPF | 150Hz (static) |
| D-term Primary LPF | 75-150Hz (dynamic) |
| D-term Secondary LPF | 150Hz (static) |
| Dynamic Notch Range | 100-600Hz |
| RC Smoothing | ~3× RX packet rate |

---

## Sensor Fusion (Mahony AHRS)

**Implementation:** `src/main/flight/imu.c:212` (`imuMahonyAHRSupdate()`)

### Algorithm Overview

Complementary filter using quaternion representation with accelerometer correction and optional magnetometer/GPS heading.

### Fusion Steps

#### 1. Error Calculation

```c
// Accelerometer error (gravity vector comparison)
// error = measured_gravity × estimated_gravity
ex = ay * rMat[2][2] - az * rMat[2][1];
ey = az * rMat[2][0] - ax * rMat[2][2];
ez = ax * rMat[2][1] - ay * rMat[2][0];
```

Only used when accelerometer magnitude is 0.9g to 1.1g (valid gravity reading).

#### 2. PI Correction

```c
// Integral term (gyro bias correction)
if (spin_rate < SPIN_RATE_LIMIT) {
    integralFBx += Ki * ex * dt;
    integralFBy += Ki * ey * dt;
    integralFBz += Ki * ez * dt;
}

// Apply corrections to gyro
gx += Kp * ex + integralFBx;
gy += Kp * ey + integralFBy;
gz += Kp * ez + integralFBz;
```

Default gains: Kp = 0.25, Ki = 0 (no integral by default)

#### 3. Quaternion Integration

```c
// Scale rotation rate by dt
gx *= 0.5 * dt;
gy *= 0.5 * dt;
gz *= 0.5 * dt;

// Quaternion kinematics
q.w += -q.x*gx - q.y*gy - q.z*gz;
q.x +=  q.w*gx + q.y*gz - q.z*gy;
q.y +=  q.w*gy - q.x*gz + q.z*gx;
q.z +=  q.w*gz + q.x*gy - q.y*gx;

// Normalize
recipNorm = invSqrt(q.w² + q.x² + q.y² + q.z²);
q.w *= recipNorm;
q.x *= recipNorm;
q.y *= recipNorm;
q.z *= recipNorm;
```

#### 4. Rotation Matrix and Euler Angles

```c
// Euler angle extraction (imu.c:299-320)
attitude.roll  = atan2(rMat[2][1], rMat[2][2]);
attitude.pitch = acos(-rMat[2][0]);
attitude.yaw   = -atan2(rMat[1][0], rMat[0][0]);
```

Output in decidegrees (×10 for display).

### Heading Correction Sources

| Source | Usage |
|--------|-------|
| Magnetometer | Earth frame heading reference |
| GPS COG | Course-over-ground heading (suppressed during turns) |

GPS heading gain is suppressed:
- At low speed (< 1 m/s)
- During yaw stick input
- When banked > 12°

---

## Feedforward Control

**Implementation:** `src/main/fc/rc.c:429-539`

### Calculation

```c
// Setpoint rate of change
setpointSpeed = (setpoint - prevSetpoint) / rxInterval;

// Smoothing
setpointSpeed = pt1FilterApply(&filterSetpointSpeed[axis], setpointSpeed);

// Final feedforward
pidData[axis].F = Kf * setpointSpeed;
```

### Features

#### Jitter Attenuation

Reduces feedforward when stick movement is small:

```c
jitterAttenuator = ((rcCommandDelta + prevRcCommandDelta) * 0.5 + 1.0) * jitterFactorInv;
jitterAttenuator = MIN(jitterAttenuator, 1.0);
```

#### Duplicate Packet Handling

Interpolates setpoint speed during missed RX packets to maintain smooth feedforward.

#### Averaging

Optional 2-4 point moving average to smooth discrete RC packet steps.

### RC Smoothing

**Implementation:** `rc.c:339-426`

PT3 filters applied to:
- Setpoint
- Feedforward
- RC deflection
- Throttle

Cutoff calculation:
- **Auto**: Based on detected RX packet rate (typically 100-500Hz)
- **Manual**: User-configurable fixed cutoff
- **Minimum**: 15Hz to prevent over-smoothing

---

## Dynamic Filtering

### Dynamic Notch Filter

**Implementation:** `src/main/flight/dyn_notch_filter.c`

#### Algorithm: SDFT-Based Peak Detection

Uses Sliding Discrete Fourier Transform (not FFT) for efficient real-time frequency analysis.

| Parameter | Value |
|-----------|-------|
| Window Size | 72 samples |
| Frequency Bins | 36 usable |
| Resolution | ~18.5Hz per bin at 8kHz |
| Peaks Tracked | 1-4 per axis |

#### Update Cycle

4-step state machine per axis:
1. `STEP_WINDOW`: Apply windowing function
2. `STEP_DETECT_PEAKS`: Find frequency peaks in SDFT output
3. `STEP_CALC_FREQUENCIES`: Calculate peak frequencies
4. `STEP_UPDATE_FILTERS`: Update notch coefficients

Peak frequencies smoothed with PT1 filter (4Hz cutoff).

### RPM Filter

**Implementation:** `src/main/flight/rpm_filter.c`

Uses bidirectional DShot motor telemetry to place notches at motor RPM harmonics.

```c
notch_frequency = motor_rpm / 60 * (harmonic + 1)
```

| Parameter | Typical Value |
|-----------|---------------|
| Q-Factor | 500 (stored as Q×10) |
| Harmonics | 1-3 per motor |
| Fade Range | Smooth disable at min frequency |

Updates are batched to prevent CPU overload.

---

## Motor Mixing

**Implementation:** `src/main/flight/mixer.c:695` (`mixerUpdate()`)

### Mixing Equation

```c
for (int i = 0; i < motorCount; i++) {
    motorMix[i] = scaledAxisPidRoll  * mixer[i].roll  +
                  scaledAxisPidPitch * mixer[i].pitch +
                  scaledAxisPidYaw   * mixer[i].yaw;

    motorOutput[i] = throttle + motorMix[i];
}
```

### Mixer Structure

```c
typedef struct motorMixer_s {
    float roll;      // Roll PID contribution coefficient
    float pitch;     // Pitch PID contribution coefficient
    float yaw;       // Yaw PID contribution coefficient
    float throttle;  // Base throttle contribution
} motorMixer_t;
```

### Example: Quadcopter X

```
Motor 1 (Front-Right):  roll=+1.0, pitch=+1.0, yaw=+1.0
Motor 2 (Rear-Left):    roll=+1.0, pitch=-1.0, yaw=+1.0
Motor 3 (Front-Left):   roll=-1.0, pitch=+1.0, yaw=-1.0
Motor 4 (Rear-Right):   roll=-1.0, pitch=-1.0, yaw=-1.0
```

### Output Processing

1. **Motor Mix Range**: Normalize to fit 0-1 range
2. **Airmode**: Shift output range to maintain control at zero throttle
3. **Thrust Linearization**: Compensate for non-linear motor response
4. **Dynamic Idle**: Adjust minimum motor output based on conditions
5. **PWM Conversion**: Scale 0-1 to PWM range (1000-2000μs typical)

---

## Flight Modes

### Rate Mode (Acro)

Default mode for FPV flying.

- Stick position = rotation rate setpoint
- Gyro feedback controls rate of rotation
- No attitude limiting or leveling

### Angle Mode

Self-leveling mode with attitude limits.

```c
// Outer loop: angle error to rate setpoint
angleTarget = rcCommand * angle_limit;  // Default 60°
angleError = angleTarget - currentAngle;
rateSetpoint = Kp_level * angleError;

// Inner loop: normal rate PID
```

Cascaded controller architecture:
1. Outer loop generates rate setpoint from angle error
2. Inner loop tracks that rate using standard PID

### Horizon Mode

Blend of Rate and Angle modes.

- Near stick center: Angle mode behavior (self-leveling)
- At stick edges: Rate mode behavior (no leveling)
- Smooth transition based on stick deflection

---

## Key Parameters

### Gain Limits

| Parameter | Value |
|-----------|-------|
| `PID_GAIN_MAX` | 250 (in 0.1 units) |
| `F_GAIN_MAX` | 1000 |
| `PIDSUM_LIMIT` | 500 (roll/pitch) |
| `PIDSUM_LIMIT_YAW` | 400 |

### Loop Timing (8kHz F722 Example)

| Component | Frequency | Period |
|-----------|-----------|--------|
| PID Loop | 8000Hz | 125μs |
| IMU Update | 4000Hz | 250μs |
| Mixer Update | 8000Hz | 125μs |
| Dynamic Notch | ~666Hz | 1.5ms |

---

## Source File Reference

| Component | File | Key Function |
|-----------|------|--------------|
| PID Controller | `src/main/flight/pid.c` | `pidController()` L1113 |
| PID Initialization | `src/main/flight/pid_init.c` | `pidInitFilters()` L131 |
| Sensor Fusion | `src/main/flight/imu.c` | `imuMahonyAHRSupdate()` L212 |
| Attitude Calculation | `src/main/flight/imu.c` | `imuUpdateEulerAngles()` L299 |
| RC Input/Setpoint | `src/main/fc/rc.c` | `getSetpointRate()` L116 |
| Feedforward | `src/main/fc/rc.c` | `calculateFeedforward()` L429 |
| Motor Mixer | `src/main/flight/mixer.c` | `mixerUpdate()` L695 |
| Gyro Filtering | `src/main/sensors/gyro_filter_impl.c` | Filter pipeline L23-87 |
| Dynamic Notch | `src/main/flight/dyn_notch_filter.c` | `dynNotchUpdate()` L215 |
| RPM Filter | `src/main/flight/rpm_filter.c` | `rpmFilterUpdate()` L110 |
| Filter Library | `src/main/common/filter.c` | PT1/PT2/PT3/Biquad implementations |
| Core Loop | `src/main/fc/core.c` | Main scheduler integration |
