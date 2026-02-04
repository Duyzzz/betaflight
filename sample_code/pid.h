/*
 * PID Controller for flight controller
 * Simplified version based on Betaflight's src/main/flight/pid.c
 *
 * Implements a 2DOF (Two Degrees of Freedom) PID controller:
 * - Feedback path: P, I, D acting on error
 * - Feedforward path: F acting on setpoint derivative
 *
 * Key concepts:
 * - Error = Setpoint - Measurement (what we want - what we have)
 * - P: Proportional to current error
 * - I: Integral of error over time (removes steady-state error)
 * - D: Derivative of measurement (dampens oscillations)
 * - F: Feedforward from setpoint changes (improves response)
 */

#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "filter.h"

// Axis indices
typedef enum {
    AXIS_ROLL = 0,
    AXIS_PITCH,
    AXIS_YAW,
    AXIS_COUNT
} axis_e;

// Scaling factors (from Betaflight)
// These convert configurator values (0-250) to actual gains
#define PTERM_SCALE 0.032029f
#define ITERM_SCALE 0.244381f
#define DTERM_SCALE 0.000529f
#define FEEDFORWARD_SCALE 0.013754f

// Output limits
#define PID_SUM_LIMIT      500.0f   // Max PID output for roll/pitch
#define PID_SUM_LIMIT_YAW  400.0f   // Max PID output for yaw
#define ITERM_LIMIT        400.0f   // Max iTerm accumulation

/*
 * PID gains structure
 * Values are in "configurator units" (0-250 range)
 */
typedef struct {
    uint8_t P;      // Proportional gain
    uint8_t I;      // Integral gain
    uint8_t D;      // Derivative gain
    uint16_t F;     // Feedforward gain
} pidGains_t;

/*
 * Computed PID coefficients (actual multipliers)
 */
typedef struct {
    float Kp;       // Proportional coefficient
    float Ki;       // Integral coefficient
    float Kd;       // Derivative coefficient
    float Kf;       // Feedforward coefficient
} pidCoefficient_t;

/*
 * PID output for one axis
 */
typedef struct {
    float P;        // Proportional term output
    float I;        // Integral term output
    float D;        // Derivative term output
    float F;        // Feedforward term output
    float Sum;      // Total PID output (P + I + D + F)
} pidAxisData_t;

/*
 * D-term lowpass filter (selectable type)
 */
typedef union {
    pt1Filter_t pt1;
    pt2Filter_t pt2;
    pt3Filter_t pt3;
    biquadFilter_t biquad;
} dtermLowpass_t;

/*
 * TPA (Throttle PID Attenuation) configuration
 * Reduces D (and optionally P) at high throttle to prevent oscillation
 */
typedef struct {
    float breakpoint;   // Throttle level where TPA starts (0.0-1.0)
    float rate;         // Attenuation rate (0.0-1.0, typically 0.5-0.75)
    bool attenuateP;    // Also attenuate P term (TPA mode PD vs D)
} tpaConfig_t;

/*
 * Main PID controller state
 */
typedef struct {
    // Configuration
    float dT;                               // Sample time in seconds
    float pidFrequency;                     // PID loop frequency in Hz
    pidGains_t gains[AXIS_COUNT];           // Raw gains per axis
    pidCoefficient_t coef[AXIS_COUNT];      // Computed coefficients

    // D-term filtering
    lowpassFilterType_e dtermFilterType;    // PT1, PT2, PT3, or BIQUAD
    dtermLowpass_t dtermLowpass[AXIS_COUNT];
    float dtermLowpassHz;                   // D-term filter cutoff

    // State
    float previousGyroRate[AXIS_COUNT];     // For D-term calculation
    float previousSetpoint[AXIS_COUNT];     // For feedforward calculation

    // Output
    pidAxisData_t output[AXIS_COUNT];       // PID outputs per axis

    // TPA
    tpaConfig_t tpa;
    float tpaFactor;                        // Current TPA multiplier (0-1)

    // Limits
    float itermLimit;                       // Max iTerm value
    float pidSumLimit;                      // Max PID sum for roll/pitch
    float pidSumLimitYaw;                   // Max PID sum for yaw

} pidController_t;

/*
 * Initialize PID controller
 *
 * @param pid       PID controller state
 * @param loopHz    Control loop frequency in Hz (e.g., 8000)
 */
void pidInit(pidController_t *pid, float loopHz);

/*
 * Set PID gains for an axis
 *
 * @param pid   PID controller state
 * @param axis  Axis index (ROLL, PITCH, YAW)
 * @param P     Proportional gain (0-250)
 * @param I     Integral gain (0-250)
 * @param D     Derivative gain (0-250)
 * @param F     Feedforward gain (0-2000)
 */
void pidSetGains(pidController_t *pid, axis_e axis, uint8_t P, uint8_t I, uint8_t D, uint16_t F);

/*
 * Configure D-term lowpass filter
 *
 * @param pid       PID controller state
 * @param type      Filter type (FILTER_PT1, FILTER_PT2, FILTER_PT3, FILTER_BIQUAD)
 * @param cutoffHz  Filter cutoff frequency in Hz
 */
void pidSetDtermFilter(pidController_t *pid, lowpassFilterType_e type, float cutoffHz);

/*
 * Configure TPA (Throttle PID Attenuation)
 *
 * @param pid           PID controller state
 * @param breakpoint    Throttle level where TPA starts (0.0-1.0, e.g., 0.65)
 * @param rate          Attenuation at full throttle (0.0-1.0, e.g., 0.65 = 65% reduction)
 * @param attenuateP    Also attenuate P term (true for TPA mode PD)
 */
void pidSetTpa(pidController_t *pid, float breakpoint, float rate, bool attenuateP);

/*
 * Update TPA factor based on current throttle
 *
 * @param pid       PID controller state
 * @param throttle  Current throttle level (0.0-1.0)
 */
void pidUpdateTpa(pidController_t *pid, float throttle);

/*
 * Reset iTerm accumulators (e.g., on arm/disarm)
 *
 * @param pid   PID controller state
 */
void pidResetIterm(pidController_t *pid);

/*
 * Run PID controller for one iteration
 *
 * This is the main PID function called at loop rate.
 *
 * @param pid           PID controller state
 * @param axis          Axis index (ROLL, PITCH, YAW)
 * @param setpoint      Desired rate in degrees/second
 * @param gyroRate      Measured rate from gyro in degrees/second
 * @return              PID output (sum of P+I+D+F)
 */
float pidCalculate(pidController_t *pid, axis_e axis, float setpoint, float gyroRate);

/*
 * Get individual PID term output
 */
float pidGetP(const pidController_t *pid, axis_e axis);
float pidGetI(const pidController_t *pid, axis_e axis);
float pidGetD(const pidController_t *pid, axis_e axis);
float pidGetF(const pidController_t *pid, axis_e axis);
float pidGetSum(const pidController_t *pid, axis_e axis);
