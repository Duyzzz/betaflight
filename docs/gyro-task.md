# TASK_GYRO Execution

This document describes the complete execution flow of TASK_GYRO, from hardware register reads to accumulated samples ready for filtering.

## Table of Contents

- [Overview](#overview)
- [Data Flow Diagram](#data-flow-diagram)
- [Entry Point](#entry-point)
- [Hardware Read](#hardware-read)
- [Sensor Processing](#sensor-processing)
- [Calibration](#calibration)
- [Scale Factor](#scale-factor)
- [Accumulation](#accumulation)
- [Key Data Structures](#key-data-structures)
- [Timing](#timing)
- [Source File Reference](#source-file-reference)

---

## Overview

TASK_GYRO is the highest-priority task in Betaflight, running at 8kHz (125µs period) on most modern flight controllers. Its job is to:

1. Read raw gyro data from the sensor chip via SPI/I2C
2. Subtract calibration offset (gyro zero)
3. Apply board alignment rotation
4. Scale to degrees-per-second
5. Accumulate samples for the filter task

---

## Data Flow Diagram

```
┌─────────────────────────────────────────────────────────────────────┐
│                     HARDWARE (Gyro Chip)                            │
│                                                                     │
│   MPU6500/BMI270/ICM42688 registers (0x43-0x48)                    │
│   ┌─────────────────────────────────────────┐                      │
│   │  GYRO_XOUT_H | GYRO_XOUT_L | ...        │  Raw 16-bit signed   │
│   └─────────────────────────────────────────┘                      │
└───────────────────────────┬─────────────────────────────────────────┘
                            │
                            ▼ SPI/I2C read (readFn)
┌─────────────────────────────────────────────────────────────────────┐
│  gyroADCRaw[X,Y,Z]        Raw 16-bit values from sensor            │
│  Example: [16384, -200, 50]                                         │
└───────────────────────────┬─────────────────────────────────────────┘
                            │
                            ▼ Subtract calibration offset
┌─────────────────────────────────────────────────────────────────────┐
│  gyroADC = gyroADCRaw - gyroZero                                    │
│                                                                     │
│  gyroZero = mean of ~1000 samples at boot (while stationary)       │
│  Example: [16384, -200, 50] - [5, -10, 2] = [16379, -190, 48]      │
└───────────────────────────┬─────────────────────────────────────────┘
                            │
                            ▼ Apply board alignment rotation
┌─────────────────────────────────────────────────────────────────────┐
│  alignSensorViaRotation(&gyroADC, ALIGN_CW90)                      │
│                                                                     │
│  Rotates vector if gyro chip mounted at angle on PCB               │
└───────────────────────────┬─────────────────────────────────────────┘
                            │
                            ▼ Multiply by scale factor
┌─────────────────────────────────────────────────────────────────────┐
│  gyroADC[X] * scale  →  degrees per second                         │
│                                                                     │
│  scale = 2000.0 / 32768.0 = 0.061 (for ±2000 DPS range)           │
│  Example: 16379 × 0.061 ≈ 999 deg/s                                │
└───────────────────────────┬─────────────────────────────────────────┘
                            │
                            ▼ Accumulate for downsampling
┌─────────────────────────────────────────────────────────────────────┐
│  gyro.sampleSum[X] += scaled_value                                  │
│  gyro.sampleCount++                                                 │
│                                                                     │
│  (Collected until TASK_FILTER runs)                                │
└─────────────────────────────────────────────────────────────────────┘
```

---

## Entry Point

**File:** `src/main/fc/core.c:1347-1355`

```c
FAST_CODE void taskGyroSample(timeUs_t currentTimeUs)
{
    UNUSED(currentTimeUs);
    gyroUpdate();                                    // Main sampling function
    if (pidUpdateCounter % activePidLoopDenom == 0) {
        pidUpdateCounter = 0;
    }
    pidUpdateCounter++;                              // Counter for FILTER/PID sync
}
```

The `FAST_CODE` directive places this function in fast RAM for minimal execution latency.

---

## Hardware Read

The `readFn` function pointer is set during gyro initialization and points to sensor-specific implementations.

### SPI Read (Most Common)

**File:** `src/main/drivers/accgyro/accgyro_mpu.c:264-341`

```c
bool mpuGyroReadSPI(gyroDev_t *gyro)
{
    int16_t *gyroData = (int16_t *)gyro->dev.rxBuf;

    switch (gyro->gyroModeSPI) {
    case GYRO_EXTI_INT:
    case GYRO_EXTI_NO_INT:
    {
        // Prepare SPI read command (register | 0x80 = read)
        gyro->dev.txBuf[0] = gyro->gyroDataReg | 0x80;

        // SPI transaction: 1 command byte + 6 data bytes
        busSegment_t segments[] = {
            {.u.buffers = {txBuf, rxBuf}, 7, true, NULL},
        };

        spiSequence(&gyro->dev, &segments[0]);   // Execute SPI
        spiWait(&gyro->dev);                      // Wait for completion

        // Extract big-endian 16-bit values
        gyro->gyroADCRaw[X] = __builtin_bswap16(gyroData[1]);
        gyro->gyroADCRaw[Y] = __builtin_bswap16(gyroData[2]);
        gyro->gyroADCRaw[Z] = __builtin_bswap16(gyroData[3]);
        break;
    }

    case GYRO_EXTI_INT_DMA:
    {
        // DMA mode: data already loaded asynchronously by interrupt
        gyro->gyroADCRaw[X] = __builtin_bswap16(gyroData[idx]);
        gyro->gyroADCRaw[Y] = __builtin_bswap16(gyroData[idx + 1]);
        gyro->gyroADCRaw[Z] = __builtin_bswap16(gyroData[idx + 2]);
        break;
    }
    }

    return true;
}
```

### I2C Read (Legacy)

**File:** `src/main/drivers/accgyro/accgyro_mpu.c:202-216`

```c
bool mpuGyroRead(gyroDev_t *gyro)
{
    uint8_t data[6];

    // Read 6 bytes from gyro data register
    const bool ack = busReadRegisterBuffer(&gyro->dev,
                                           gyro->gyroDataReg,
                                           data, 6);
    if (!ack) {
        return false;
    }

    // Combine high and low bytes into 16-bit signed values
    gyro->gyroADCRaw[X] = (int16_t)((data[0] << 8) | data[1]);
    gyro->gyroADCRaw[Y] = (int16_t)((data[2] << 8) | data[3]);
    gyro->gyroADCRaw[Z] = (int16_t)((data[4] << 8) | data[5]);

    return true;
}
```

### Hardware Read Modes

| Mode | Description | Latency |
|------|-------------|---------|
| `GYRO_EXTI_INT` | Interrupt-triggered SPI read | Lowest |
| `GYRO_EXTI_INT_DMA` | DMA transfer on interrupt (no wait) | Lowest |
| `GYRO_EXTI_NO_INT` | Polling-based SPI read | Higher |

### Gyro Register Addresses

| Chip | Data Register | Format |
|------|---------------|--------|
| MPU6500 | 0x43 | Big-endian 16-bit |
| BMI270 | 0x0C | Little-endian 16-bit |
| ICM42688 | 0x25 | Big-endian 16-bit |

---

## Sensor Processing

**File:** `src/main/sensors/gyro.c:378-406`

```c
static FAST_CODE void gyroUpdateSensor(gyroSensor_t *gyroSensor)
{
    // Step 1: Read raw data from hardware
    if (!gyroSensor->gyroDev.readFn(&gyroSensor->gyroDev)) {
        return;  // No new data available
    }
    gyroSensor->gyroDev.dataReady = false;

    // Step 2: Process if calibration complete
    if (isGyroSensorCalibrationComplete(gyroSensor)) {

        // Step 2a: Subtract calibration offset
        gyroSensor->gyroDev.gyroADC.x =
            gyroSensor->gyroDev.gyroADCRaw[X] - gyroSensor->gyroDev.gyroZero[X];
        gyroSensor->gyroDev.gyroADC.y =
            gyroSensor->gyroDev.gyroADCRaw[Y] - gyroSensor->gyroDev.gyroZero[Y];
        gyroSensor->gyroDev.gyroADC.z =
            gyroSensor->gyroDev.gyroADCRaw[Z] - gyroSensor->gyroDev.gyroZero[Z];

        // Step 2b: Apply board alignment rotation
        if (gyroSensor->gyroDev.gyroAlign == ALIGN_CUSTOM) {
            alignSensorViaMatrix(&gyroSensor->gyroDev.gyroADC,
                                 &gyroSensor->gyroDev.rotationMatrix);
        } else {
            alignSensorViaRotation(&gyroSensor->gyroDev.gyroADC,
                                   gyroSensor->gyroDev.gyroAlign);
        }
    } else {
        // Still calibrating - accumulate calibration data
        performGyroCalibration(gyroSensor, gyroConfig()->gyroMovementCalibrationThreshold);
    }
}
```

### Board Alignment Options

```c
typedef enum {
    ALIGN_DEFAULT = 0,
    ALIGN_CW0_DEG = 1,
    ALIGN_CW90_DEG = 2,
    ALIGN_CW180_DEG = 3,
    ALIGN_CW270_DEG = 4,
    ALIGN_CW0_DEG_FLIP = 5,
    ALIGN_CW90_DEG_FLIP = 6,
    ALIGN_CW180_DEG_FLIP = 7,
    ALIGN_CW270_DEG_FLIP = 8,
    ALIGN_CUSTOM = 9,
} sensor_align_e;
```

---

## Calibration

**File:** `src/main/sensors/gyro.c:202-239`

Calibration runs at boot for ~1000 samples while the drone must remain stationary.

```c
void performGyroCalibration(gyroSensor_t *gyroSensor,
                            uint8_t gyroMovementCalibrationThreshold)
{
    for (int axis = 0; axis < XYZ_AXIS_COUNT; axis++) {

        // On first calibration cycle, reset sums
        if (isOnFirstGyroCalibrationCycle(&gyroSensor->calibration)) {
            gyroSensor->calibration.sum[axis] = 0.0f;
            devClear(&gyroSensor->calibration.var[axis]);
            gyroSensor->gyroDev.gyroZero[axis] = 0.0f;
        }

        // Accumulate raw readings
        gyroSensor->calibration.sum[axis] += gyroSensor->gyroDev.gyroADCRaw[axis];
        devPush(&gyroSensor->calibration.var[axis], gyroSensor->gyroDev.gyroADCRaw[axis]);

        // On final calibration cycle
        if (isOnFinalGyroCalibrationCycle(&gyroSensor->calibration)) {
            const float stddev = devStandardDeviation(&gyroSensor->calibration.var[axis]);

            // Check for movement (abort if too much variance)
            if (gyroMovementCalibrationThreshold && stddev > gyroMovementCalibrationThreshold) {
                // Restart calibration - drone was moving
                gyroSetCalibrationCycles(gyroSensor);
            } else {
                // Calculate zero offset as mean
                gyroSensor->gyroDev.gyroZero[axis] =
                    gyroSensor->calibration.sum[axis] / gyroCalculateCalibratingCycles();
            }
        }
    }
}
```

### Calibration Parameters

| Parameter | Value | Description |
|-----------|-------|-------------|
| Samples | ~1000 | Number of samples to average |
| Duration | ~0.5s | At 2kHz gyro rate |
| Movement threshold | Configurable | Standard deviation limit |

### Why Calibration?

Gyro sensors have a small DC offset that varies per chip and with temperature. Without calibration:

```
Stationary drone reports: [5, -10, 2] deg/s  (should be [0, 0, 0])
                           ↓
After calibration offset subtracted: [0, 0, 0] deg/s
```

---

## Scale Factor

**File:** `src/main/drivers/accgyro/accgyro.h:41-42`

```c
#define GYRO_SCALE_2000DPS (2000.0f / (1 << 15))   // = 0.06103515625
#define GYRO_SCALE_4000DPS (4000.0f / (1 << 15))   // = 0.12207031250
```

### Conversion Formula

```
rotation_rate_dps = raw_adc_value × scale_factor

Example (±2000 DPS range):
  Raw ADC: 32767 (maximum positive value)
  Scale: 0.061035
  Result: 32767 × 0.061035 ≈ 2000 deg/s
```

### Scale Factor by Gyro Range

| Range | Scale Factor | Max Rate |
|-------|--------------|----------|
| ±250 DPS | 0.00763 | 250 deg/s |
| ±500 DPS | 0.01526 | 500 deg/s |
| ±1000 DPS | 0.03052 | 1000 deg/s |
| ±2000 DPS | 0.06104 | 2000 deg/s |
| ±4000 DPS | 0.12207 | 4000 deg/s |

Most flight controllers use ±2000 DPS for the best balance of resolution and range.

---

## Accumulation

**File:** `src/main/sensors/gyro.c:408-445`

```c
FAST_CODE void gyroUpdate(void)
{
    float adcSum[XYZ_AXIS_COUNT] = {0};
    float active = 0;

    // Process each enabled gyro sensor
    for (int i = 0; i < GYRO_COUNT; i++) {
        if (gyro.gyroEnabledBitmask & GYRO_MASK(i)) {
            gyroUpdateSensor(&gyro.gyroSensor[i]);

            if (isGyroSensorCalibrationComplete(&gyro.gyroSensor[i])) {
                // Scale to deg/s and accumulate
                adcSum[X] += gyro.gyroSensor[i].gyroDev.gyroADC.x *
                             gyro.gyroSensor[i].gyroDev.scale;
                adcSum[Y] += gyro.gyroSensor[i].gyroDev.gyroADC.y *
                             gyro.gyroSensor[i].gyroDev.scale;
                adcSum[Z] += gyro.gyroSensor[i].gyroDev.gyroADC.z *
                             gyro.gyroSensor[i].gyroDev.scale;
                active++;
            }
        }
    }

    // Average across all enabled sensors (if multiple gyros)
    if (active != 0) {
        gyro.gyroADC[X] = adcSum[X] / active;
        gyro.gyroADC[Y] = adcSum[Y] / active;
        gyro.gyroADC[Z] = adcSum[Z] / active;
    }

    // Accumulate for downsampling
    if (gyro.downsampleFilterEnabled) {
        // Use lowpass2 filter for downsampling
        gyro.sampleSum[X] = gyro.lowpass2FilterApplyFn(..., gyro.gyroADC[X]);
        gyro.sampleSum[Y] = gyro.lowpass2FilterApplyFn(..., gyro.gyroADC[Y]);
        gyro.sampleSum[Z] = gyro.lowpass2FilterApplyFn(..., gyro.gyroADC[Z]);
    } else {
        // Simple accumulation for averaging
        gyro.sampleSum[X] += gyro.gyroADC[X];
        gyro.sampleSum[Y] += gyro.gyroADC[Y];
        gyro.sampleSum[Z] += gyro.gyroADC[Z];
        gyro.sampleCount++;
    }
}
```

### Why Accumulate?

When gyro runs faster than the filter task:

```
Example: 8kHz gyro, 4kHz filter (activePidLoopDenom = 2)

TASK_GYRO cycle 1: sampleSum += sample1, sampleCount = 1
TASK_GYRO cycle 2: sampleSum += sample2, sampleCount = 2
TASK_FILTER runs:  average = sampleSum / sampleCount
                   sampleSum = 0, sampleCount = 0
TASK_GYRO cycle 3: sampleSum += sample3, sampleCount = 1
...
```

---

## Key Data Structures

### gyro_t (Main Gyro Structure)

**File:** `src/main/sensors/gyro.h`

```c
typedef struct gyro_s {
    // Sampling configuration
    uint16_t sampleRateHz;              // 8000 Hz typical
    uint32_t sampleLooptime;            // 125 µs for 8kHz
    uint32_t targetLooptime;            // PID loop time

    // Data arrays
    float gyroADC[XYZ_AXIS_COUNT];      // Scaled, unfiltered (deg/s)
    float gyroADCf[XYZ_AXIS_COUNT];     // Final filtered output
    float sampleSum[XYZ_AXIS_COUNT];    // Accumulation for downsampling
    uint8_t sampleCount;                // Counter for averaging

    // Filters
    gyroLowpassFilter_t lowpassFilter[XYZ_AXIS_COUNT];
    gyroLowpassFilter_t lowpass2Filter[XYZ_AXIS_COUNT];
    biquadFilter_t notchFilter1[XYZ_AXIS_COUNT];
    biquadFilter_t notchFilter2[XYZ_AXIS_COUNT];

    // Sensor management
    gyroSensor_t gyroSensor[GYRO_COUNT];
    uint8_t gyroEnabledBitmask;
    gyroDev_t *rawSensorDev;            // For debug
} gyro_t;
```

### gyroDev_t (Per-Sensor Hardware Interface)

**File:** `src/main/drivers/accgyro/accgyro.h`

```c
typedef struct gyroDev_s {
    // Hardware interface
    sensorGyroReadFuncPtr readFn;       // Points to mpuGyroRead or mpuGyroReadSPI
    extDevice_t dev;                    // SPI/I2C device descriptor
    uint8_t gyroDataReg;                // Register address for gyro data

    // Raw data
    int16_t gyroADCRaw[XYZ_AXIS_COUNT]; // Raw 16-bit sensor values

    // Calibration
    float gyroZero[XYZ_AXIS_COUNT];     // Calibration offset

    // Scaling
    float scale;                        // 0.061 for 2000 DPS

    // Processed data
    vector3_t gyroADC;                  // After offset & alignment

    // Board alignment
    sensor_align_e gyroAlign;           // ALIGN_CW90, etc.
    matrix33_t rotationMatrix;          // Custom rotation
} gyroDev_t;
```

### Data at Each Stage

| Variable | Type | Units | Description |
|----------|------|-------|-------------|
| `gyroADCRaw[3]` | int16_t | ADC counts | Raw from sensor |
| `gyroZero[3]` | float | ADC counts | Calibration offset |
| `gyroADC` | vector3_t | ADC counts | After offset & alignment |
| `gyro.gyroADC[3]` | float | deg/s | Scaled, unfiltered |
| `gyro.sampleSum[3]` | float | deg/s | Accumulated for filter |
| `gyro.gyroADCf[3]` | float | deg/s | Final filtered (after TASK_FILTER) |

---

## Timing

### Execution Time Breakdown

| Stage | Duration |
|-------|----------|
| SPI transaction (6 bytes) | ~3-5 µs |
| Calibration offset subtract | ~0.1 µs |
| Board alignment rotation | ~0.5 µs |
| Scale multiplication | ~0.1 µs |
| Accumulation | ~0.3 µs |
| **Total TASK_GYRO** | **~5-10 µs** |

### Task Period

| Gyro Rate | Period | Samples per PID (4kHz) |
|-----------|--------|------------------------|
| 8 kHz | 125 µs | 2 |
| 4 kHz | 250 µs | 1 |
| 2 kHz | 500 µs | 0.5 (PID runs 2× per gyro) |

---

## Complete Execution Summary

```
taskGyroSample()                          [fc/core.c:1347]
    │
    ├── gyroUpdate()                      [sensors/gyro.c:408]
    │       │
    │       ├── for each enabled gyro:
    │       │       │
    │       │       └── gyroUpdateSensor()    [sensors/gyro.c:378]
    │       │               │
    │       │               ├── readFn()      [drivers/accgyro/accgyro_mpu.c]
    │       │               │   └── SPI/I2C read → gyroADCRaw[3]
    │       │               │
    │       │               ├── Subtract gyroZero[3]
    │       │               │   └── gyroADC = gyroADCRaw - gyroZero
    │       │               │
    │       │               └── alignSensorViaRotation()
    │       │                   └── Apply board rotation matrix
    │       │
    │       ├── Average across sensors (if multiple)
    │       │   └── gyro.gyroADC[axis] = sum / count
    │       │
    │       ├── Scale to deg/s
    │       │   └── gyroADC[axis] *= scale (0.061)
    │       │
    │       └── Accumulate for filter task
    │           └── sampleSum[axis] += gyroADC[axis]
    │           └── sampleCount++
    │
    └── pidUpdateCounter++                [fc/core.c:1354]
        └── Counter for FILTER/PID synchronization
```

---

## Source File Reference

| Function | File | Lines | Purpose |
|----------|------|-------|---------|
| `taskGyroSample` | `fc/core.c` | 1347-1355 | Task entry point |
| `gyroUpdate` | `sensors/gyro.c` | 408-445 | Main sampling logic |
| `gyroUpdateSensor` | `sensors/gyro.c` | 378-406 | Per-sensor processing |
| `performGyroCalibration` | `sensors/gyro.c` | 202-239 | Boot calibration |
| `mpuGyroReadSPI` | `drivers/accgyro/accgyro_mpu.c` | 264-341 | SPI read |
| `mpuGyroRead` | `drivers/accgyro/accgyro_mpu.c` | 202-216 | I2C read |
| `alignSensorViaRotation` | `common/sensor_alignment.c` | - | Board rotation |
| TASK_GYRO definition | `fc/tasks.c` | 372 | Task config |
| `gyro_t` struct | `sensors/gyro.h` | 74-127 | Main data structure |
| `gyroDev_t` struct | `drivers/accgyro/accgyro.h` | 100-138 | Hardware interface |
