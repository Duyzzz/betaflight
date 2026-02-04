/*
 * PID Controller for flight controller
 * Simplified version based on Betaflight's src/main/flight/pid.c
 *
 * 2DOF PID Controller Theory:
 * ===========================
 *
 * Traditional PID acts only on error:
 *   output = Kp*e + Ki*∫e*dt + Kd*de/dt
 *   where e = setpoint - measurement
 *
 * Problem: Derivative of error includes setpoint changes, causing "derivative kick"
 * when setpoint changes suddenly.
 *
 * Solution: 2DOF PID separates setpoint and measurement handling:
 *   P: Acts on error (setpoint - measurement)
 *   I: Acts on error
 *   D: Acts on -measurement only (avoids derivative kick)
 *   F: Feedforward acts on setpoint derivative (improves response)
 *
 * This gives:
 *   output = Kp*(r-y) + Ki*∫(r-y)*dt - Kd*dy/dt + Kf*dr/dt
 *   where r = setpoint, y = measurement
 *
 * The negative sign on D is because we want to oppose rate of change in
 * the measurement direction (damping).
 */

#include <string.h>
#include <math.h>

#include "platform.h"
#include "maths.h"
#include "filter.h"
#include "pid.h"

/*
 * Default PID gains (from Betaflight defaults)
 */
static const pidGains_t defaultGains[AXIS_COUNT] = {
    [AXIS_ROLL]  = { .P = 45, .I = 80, .D = 30, .F = 120 },
    [AXIS_PITCH] = { .P = 47, .I = 84, .D = 34, .F = 125 },
    [AXIS_YAW]   = { .P = 45, .I = 80, .D = 0,  .F = 120 },
};

/*
 * Convert configurator gain values to actual coefficients
 */
static void computeCoefficients(pidController_t *pid, axis_e axis)
{
    pid->coef[axis].Kp = pid->gains[axis].P * PTERM_SCALE;
    pid->coef[axis].Ki = pid->gains[axis].I * ITERM_SCALE;
    pid->coef[axis].Kd = pid->gains[axis].D * DTERM_SCALE;
    pid->coef[axis].Kf = pid->gains[axis].F * FEEDFORWARD_SCALE;
}

/*
 * Initialize D-term filter for one axis
 */
static void initDtermFilter(pidController_t *pid, axis_e axis)
{
    const float dT = pid->dT;
    const float cutoffHz = pid->dtermLowpassHz;

    if (cutoffHz <= 0) {
        return;  // No filtering
    }

    switch (pid->dtermFilterType) {
    case FILTER_PT1:
        pt1FilterInit(&pid->dtermLowpass[axis].pt1, pt1FilterGain(cutoffHz, dT));
        break;
    case FILTER_PT2:
        pt2FilterInit(&pid->dtermLowpass[axis].pt2, pt2FilterGain(cutoffHz, dT));
        break;
    case FILTER_PT3:
        pt3FilterInit(&pid->dtermLowpass[axis].pt3, pt3FilterGain(cutoffHz, dT));
        break;
    case FILTER_BIQUAD:
        biquadFilterInitLPF(&pid->dtermLowpass[axis].biquad, cutoffHz,
                           (uint32_t)(1000000.0f / pid->pidFrequency));
        break;
    }
}

/*
 * Apply D-term filter to gyro rate
 */
static float applyDtermFilter(pidController_t *pid, axis_e axis, float input)
{
    if (pid->dtermLowpassHz <= 0) {
        return input;  // No filtering
    }

    switch (pid->dtermFilterType) {
    case FILTER_PT1:
        return pt1FilterApply(&pid->dtermLowpass[axis].pt1, input);
    case FILTER_PT2:
        return pt2FilterApply(&pid->dtermLowpass[axis].pt2, input);
    case FILTER_PT3:
        return pt3FilterApply(&pid->dtermLowpass[axis].pt3, input);
    case FILTER_BIQUAD:
        return biquadFilterApply(&pid->dtermLowpass[axis].biquad, input);
    default:
        return input;
    }
}

void pidInit(pidController_t *pid, float loopHz)
{
    memset(pid, 0, sizeof(*pid));

    // Timing
    pid->pidFrequency = loopHz;
    pid->dT = 1.0f / loopHz;

    // Default gains
    for (int axis = 0; axis < AXIS_COUNT; axis++) {
        pid->gains[axis] = defaultGains[axis];
        computeCoefficients(pid, axis);
    }

    // Default D-term filter: PT1 at 100Hz
    pid->dtermFilterType = FILTER_PT1;
    pid->dtermLowpassHz = 100.0f;
    for (int axis = 0; axis < AXIS_COUNT; axis++) {
        initDtermFilter(pid, axis);
    }

    // Default TPA: 65% reduction starting at throttle 0.65
    pid->tpa.breakpoint = 0.65f;
    pid->tpa.rate = 0.65f;
    pid->tpa.attenuateP = false;  // D only by default
    pid->tpaFactor = 1.0f;

    // Limits
    pid->itermLimit = ITERM_LIMIT;
    pid->pidSumLimit = PID_SUM_LIMIT;
    pid->pidSumLimitYaw = PID_SUM_LIMIT_YAW;
}

void pidSetGains(pidController_t *pid, axis_e axis, uint8_t P, uint8_t I, uint8_t D, uint16_t F)
{
    if (axis >= AXIS_COUNT) return;

    pid->gains[axis].P = P;
    pid->gains[axis].I = I;
    pid->gains[axis].D = D;
    pid->gains[axis].F = F;

    computeCoefficients(pid, axis);
}

void pidSetDtermFilter(pidController_t *pid, lowpassFilterType_e type, float cutoffHz)
{
    pid->dtermFilterType = type;
    pid->dtermLowpassHz = cutoffHz;

    for (int axis = 0; axis < AXIS_COUNT; axis++) {
        initDtermFilter(pid, axis);
    }
}

void pidSetTpa(pidController_t *pid, float breakpoint, float rate, bool attenuateP)
{
    pid->tpa.breakpoint = constrainf(breakpoint, 0.0f, 1.0f);
    pid->tpa.rate = constrainf(rate, 0.0f, 1.0f);
    pid->tpa.attenuateP = attenuateP;
}

void pidUpdateTpa(pidController_t *pid, float throttle)
{
    /*
     * TPA (Throttle PID Attenuation)
     *
     * Purpose: At high throttle, motors are more responsive, which can cause
     * oscillations if PID gains are too high. TPA reduces gains at high throttle.
     *
     * Formula:
     *   if throttle < breakpoint: tpaFactor = 1.0 (no attenuation)
     *   else: tpaFactor = 1.0 - rate * (throttle - breakpoint) / (1.0 - breakpoint)
     *
     * Example with breakpoint=0.65, rate=0.65:
     *   - At 65% throttle: factor = 1.0 (no reduction)
     *   - At 100% throttle: factor = 0.35 (65% reduction)
     */
    throttle = constrainf(throttle, 0.0f, 1.0f);

    if (throttle <= pid->tpa.breakpoint) {
        pid->tpaFactor = 1.0f;
    } else {
        float tpaRange = 1.0f - pid->tpa.breakpoint;
        if (tpaRange > 0.01f) {
            float tpaAmount = (throttle - pid->tpa.breakpoint) / tpaRange;
            pid->tpaFactor = 1.0f - pid->tpa.rate * tpaAmount;
        } else {
            pid->tpaFactor = 1.0f;
        }
    }

    pid->tpaFactor = constrainf(pid->tpaFactor, 0.0f, 1.0f);
}

void pidResetIterm(pidController_t *pid)
{
    for (int axis = 0; axis < AXIS_COUNT; axis++) {
        pid->output[axis].I = 0.0f;
    }
}

float pidCalculate(pidController_t *pid, axis_e axis, float setpoint, float gyroRate)
{
    if (axis >= AXIS_COUNT) return 0.0f;

    pidAxisData_t *out = &pid->output[axis];
    const pidCoefficient_t *coef = &pid->coef[axis];

    // =====================================================================
    // Error calculation
    // =====================================================================
    // Error = what we want - what we have
    // Positive error means we need to increase rotation rate
    const float error = setpoint - gyroRate;

    // =====================================================================
    // P term: Proportional to current error
    // =====================================================================
    // P reacts immediately to error but cannot eliminate steady-state error
    // Higher P = faster response but can cause oscillation
    out->P = coef->Kp * error;

    // Apply TPA to P if configured
    if (pid->tpa.attenuateP) {
        out->P *= pid->tpaFactor;
    }

    // =====================================================================
    // I term: Integral of error over time
    // =====================================================================
    // I accumulates error to eliminate steady-state offset
    // Higher I = eliminates steady-state error faster but can cause overshoot
    //
    // I[n] = I[n-1] + Ki * error * dT
    //
    // With windup limiting to prevent runaway accumulation when actuator
    // is saturated (e.g., motors at max/min)
    float iTermChange = coef->Ki * error * pid->dT;
    float newI = out->I + iTermChange;

    // Apply iTerm limit (windup protection)
    out->I = constrainf(newI, -pid->itermLimit, pid->itermLimit);

    // =====================================================================
    // D term: Derivative of measurement (not error!)
    // =====================================================================
    // D opposes rate of change - provides damping to prevent overshoot
    // We use derivative of gyro (measurement) not error to avoid "derivative kick"
    // when setpoint changes suddenly
    //
    // D = -Kd * d(gyro)/dt
    //
    // The negative sign is because:
    // - If gyro rate is increasing (positive derivative), we want to reduce output
    // - This provides damping effect
    //
    // D-term is very sensitive to noise, so heavy filtering is applied

    // Apply D-term lowpass filter to gyro rate
    float filteredGyroRate = applyDtermFilter(pid, axis, gyroRate);

    // Calculate rate of change (derivative)
    // delta = (current - previous) / dT = (current - previous) * frequency
    float delta = (filteredGyroRate - pid->previousGyroRate[axis]) * pid->pidFrequency;
    pid->previousGyroRate[axis] = filteredGyroRate;

    // Negative because we want to oppose the direction of change
    out->D = -coef->Kd * delta;

    // Always apply TPA to D (this is the main purpose of TPA)
    out->D *= pid->tpaFactor;

    // =====================================================================
    // F term: Feedforward from setpoint derivative
    // =====================================================================
    // Feedforward predicts the required output based on setpoint changes
    // This improves response to pilot input without waiting for error to build
    //
    // F = Kf * d(setpoint)/dt
    //
    // Unlike D which opposes change, F supports the direction of setpoint change
    float setpointDelta = (setpoint - pid->previousSetpoint[axis]) * pid->pidFrequency;
    pid->previousSetpoint[axis] = setpoint;

    out->F = coef->Kf * setpointDelta;

    // =====================================================================
    // Sum all terms
    // =====================================================================
    float pidSum = out->P + out->I + out->D + out->F;

    // Apply output limit
    float limit = (axis == AXIS_YAW) ? pid->pidSumLimitYaw : pid->pidSumLimit;
    out->Sum = constrainf(pidSum, -limit, limit);

    return out->Sum;
}

// Accessors for individual terms
float pidGetP(const pidController_t *pid, axis_e axis)
{
    return (axis < AXIS_COUNT) ? pid->output[axis].P : 0.0f;
}

float pidGetI(const pidController_t *pid, axis_e axis)
{
    return (axis < AXIS_COUNT) ? pid->output[axis].I : 0.0f;
}

float pidGetD(const pidController_t *pid, axis_e axis)
{
    return (axis < AXIS_COUNT) ? pid->output[axis].D : 0.0f;
}

float pidGetF(const pidController_t *pid, axis_e axis)
{
    return (axis < AXIS_COUNT) ? pid->output[axis].F : 0.0f;
}

float pidGetSum(const pidController_t *pid, axis_e axis)
{
    return (axis < AXIS_COUNT) ? pid->output[axis].Sum : 0.0f;
}
