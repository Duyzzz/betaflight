/*
 * Motor Mixer for flight controller
 * Simplified version based on Betaflight's src/main/flight/mixer.c
 *
 * Mixing Theory:
 * ==============
 *
 * Each motor's output is a weighted sum of throttle and PID outputs:
 *
 *   motor[i] = throttle * T[i] + roll * R[i] + pitch * P[i] + yaw * Y[i]
 *
 * Where T, R, P, Y are the mixing coefficients for that motor.
 *
 * For a Quad X (looking from above, front is up, motors spin as shown):
 *
 *        Front
 *     4 (CCW)   2 (CW)
 *          \ /
 *           X
 *          / \
 *     3 (CW)   1 (CCW)
 *        Rear
 *
 * Motor positions and mixing:
 *   Motor 1 (rear-right):  T=1, R=-1, P=-1, Y=-1 (CCW, so negative yaw)
 *   Motor 2 (front-right): T=1, R=-1, P=+1, Y=+1 (CW, so positive yaw)
 *   Motor 3 (rear-left):   T=1, R=+1, P=-1, Y=+1 (CW)
 *   Motor 4 (front-left):  T=1, R=+1, P=+1, Y=-1 (CCW)
 *
 * Roll right (positive): decrease right motors (1,2), increase left (3,4)
 * Pitch forward (positive): increase front motors (2,4), decrease rear (1,3)
 * Yaw right (positive): increase CW motors (2,3), decrease CCW (1,4)
 *
 * Airmode:
 * ========
 * Without airmode, at zero throttle the mixer cannot increase any motor
 * to provide PID authority. With airmode, the mixer can shift all motors
 * up (effectively adding throttle) to allow full PID control even at
 * zero commanded throttle. This is essential for rolls/flips at idle.
 */

#include <string.h>
#include <math.h>

#include "platform.h"
#include "maths.h"
#include "mixer.h"

/*
 * Predefined motor mixing configurations
 */

// Quad X (most common configuration)
static const motorMixer_t mixerQuadX[4] = {
    // Motor 1: Rear Right (CCW)
    { .throttle = 1.0f, .roll = -1.0f, .pitch = -1.0f, .yaw = -1.0f },
    // Motor 2: Front Right (CW)
    { .throttle = 1.0f, .roll = -1.0f, .pitch =  1.0f, .yaw =  1.0f },
    // Motor 3: Rear Left (CW)
    { .throttle = 1.0f, .roll =  1.0f, .pitch = -1.0f, .yaw =  1.0f },
    // Motor 4: Front Left (CCW)
    { .throttle = 1.0f, .roll =  1.0f, .pitch =  1.0f, .yaw = -1.0f },
};

// Quad + (plus configuration)
static const motorMixer_t mixerQuadPlus[4] = {
    // Motor 1: Right
    { .throttle = 1.0f, .roll = -1.0f, .pitch =  0.0f, .yaw = -1.0f },
    // Motor 2: Rear
    { .throttle = 1.0f, .roll =  0.0f, .pitch = -1.0f, .yaw =  1.0f },
    // Motor 3: Left
    { .throttle = 1.0f, .roll =  1.0f, .pitch =  0.0f, .yaw = -1.0f },
    // Motor 4: Front
    { .throttle = 1.0f, .roll =  0.0f, .pitch =  1.0f, .yaw =  1.0f },
};

// Hex X
static const motorMixer_t mixerHexX[6] = {
    // Motor 1: Rear Right
    { .throttle = 1.0f, .roll = -0.5f, .pitch = -1.0f, .yaw =  1.0f },
    // Motor 2: Front Right
    { .throttle = 1.0f, .roll = -1.0f, .pitch =  0.5f, .yaw = -1.0f },
    // Motor 3: Rear Left
    { .throttle = 1.0f, .roll =  0.5f, .pitch = -1.0f, .yaw = -1.0f },
    // Motor 4: Front Left
    { .throttle = 1.0f, .roll =  1.0f, .pitch =  0.5f, .yaw =  1.0f },
    // Motor 5: Right
    { .throttle = 1.0f, .roll = -1.0f, .pitch = -0.5f, .yaw = -1.0f },
    // Motor 6: Left
    { .throttle = 1.0f, .roll =  1.0f, .pitch = -0.5f, .yaw =  1.0f },
};

// Octo X
static const motorMixer_t mixerOctoX[8] = {
    { .throttle = 1.0f, .roll = -0.414f, .pitch =  1.0f,   .yaw = -1.0f },
    { .throttle = 1.0f, .roll = -1.0f,   .pitch =  0.414f, .yaw =  1.0f },
    { .throttle = 1.0f, .roll = -1.0f,   .pitch = -0.414f, .yaw = -1.0f },
    { .throttle = 1.0f, .roll = -0.414f, .pitch = -1.0f,   .yaw =  1.0f },
    { .throttle = 1.0f, .roll =  0.414f, .pitch = -1.0f,   .yaw = -1.0f },
    { .throttle = 1.0f, .roll =  1.0f,   .pitch = -0.414f, .yaw =  1.0f },
    { .throttle = 1.0f, .roll =  1.0f,   .pitch =  0.414f, .yaw = -1.0f },
    { .throttle = 1.0f, .roll =  0.414f, .pitch =  1.0f,   .yaw =  1.0f },
};

// Tricopter (yaw via servo, not motor differential)
static const motorMixer_t mixerTri[3] = {
    { .throttle = 1.0f, .roll = -1.0f, .pitch =  0.667f, .yaw = 0.0f },
    { .throttle = 1.0f, .roll =  1.0f, .pitch =  0.667f, .yaw = 0.0f },
    { .throttle = 1.0f, .roll =  0.0f, .pitch = -1.333f, .yaw = 0.0f },
};

static const char* mixerTypeNames[] = {
    "Quad X",
    "Quad +",
    "Hex X",
    "Octo X",
    "Tricopter",
    "Custom",
};

void mixerInit(mixer_t *mixer, mixerType_e type)
{
    memset(mixer, 0, sizeof(*mixer));

    mixer->type = type;
    mixer->yawReversed = false;
    mixer->pidSumLimit = 500.0f;
    mixer->pidMixerScaling = 1000.0f;
    mixer->motorOutputLow = MOTOR_OUTPUT_MIN;
    mixer->motorOutputHigh = MOTOR_OUTPUT_MAX;
    mixer->motorOutputIdle = 0.04f;  // 4% idle
    mixer->airmodeEnabled = false;

    // Load predefined mixer
    const motorMixer_t *predefined = NULL;
    switch (type) {
    case MIXER_QUAD_X:
        predefined = mixerQuadX;
        mixer->motorCount = 4;
        break;
    case MIXER_QUAD_PLUS:
        predefined = mixerQuadPlus;
        mixer->motorCount = 4;
        break;
    case MIXER_HEX_X:
        predefined = mixerHexX;
        mixer->motorCount = 6;
        break;
    case MIXER_OCTO_X:
        predefined = mixerOctoX;
        mixer->motorCount = 8;
        break;
    case MIXER_TRI:
        predefined = mixerTri;
        mixer->motorCount = 3;
        break;
    case MIXER_CUSTOM:
    default:
        mixer->motorCount = 4;
        // Custom mixer starts with quad X as base
        predefined = mixerQuadX;
        break;
    }

    if (predefined) {
        memcpy(mixer->motors, predefined, sizeof(motorMixer_t) * mixer->motorCount);
    }
}

void mixerSetMotor(mixer_t *mixer, uint8_t motor,
                   float throttle, float roll, float pitch, float yaw)
{
    if (motor < mixer->motorCount) {
        mixer->motors[motor].throttle = throttle;
        mixer->motors[motor].roll = roll;
        mixer->motors[motor].pitch = pitch;
        mixer->motors[motor].yaw = yaw;
    }
}

void mixerSetAirmode(mixer_t *mixer, bool enabled)
{
    mixer->airmodeEnabled = enabled;
}

void mixerSetIdlePercent(mixer_t *mixer, float idlePercent)
{
    mixer->motorOutputIdle = constrainf(idlePercent / 100.0f, 0.0f, 0.2f);
}

void mixerCalculate(mixer_t *mixer, float throttle,
                    float rollPID, float pitchPID, float yawPID)
{
    // Store throttle
    mixer->throttle = constrainf(throttle, 0.0f, 1.0f);

    // Scale PID outputs to mixer range
    const float scaledRoll = constrainf(rollPID, -mixer->pidSumLimit, mixer->pidSumLimit)
                             / mixer->pidMixerScaling;
    const float scaledPitch = constrainf(pitchPID, -mixer->pidSumLimit, mixer->pidSumLimit)
                              / mixer->pidMixerScaling;
    float scaledYaw = constrainf(yawPID, -mixer->pidSumLimit, mixer->pidSumLimit)
                      / mixer->pidMixerScaling;

    // Apply yaw reversal if configured
    if (!mixer->yawReversed) {
        scaledYaw = -scaledYaw;
    }

    // ==================================================================
    // Step 1: Calculate raw motor mix (PID contribution only)
    // ==================================================================
    float motorMix[MAX_MOTORS];
    float mixMax = 0.0f;
    float mixMin = 0.0f;

    for (uint8_t i = 0; i < mixer->motorCount; i++) {
        motorMix[i] = scaledRoll  * mixer->motors[i].roll +
                      scaledPitch * mixer->motors[i].pitch +
                      scaledYaw   * mixer->motors[i].yaw;

        if (motorMix[i] > mixMax) mixMax = motorMix[i];
        if (motorMix[i] < mixMin) mixMin = motorMix[i];
    }

    // Calculate mix range (used for anti-windup in PID)
    mixer->motorMixRange = mixMax - mixMin;

    // ==================================================================
    // Step 2: Apply airmode adjustment
    // ==================================================================
    // Airmode allows the mixer to adjust throttle to maintain full
    // PID authority. Without airmode, at zero throttle we can only
    // decrease motor outputs (which are already at minimum).
    //
    // With airmode:
    // - If mixMin < -throttle: we need to increase throttle
    // - If mixMax > (1-throttle): we need to decrease throttle

    float adjustedThrottle = mixer->throttle;

    if (mixer->airmodeEnabled) {
        // Normalize motor mix if range > 1.0 (would clip)
        if (mixer->motorMixRange > 1.0f) {
            for (uint8_t i = 0; i < mixer->motorCount; i++) {
                motorMix[i] /= mixer->motorMixRange;
            }
            mixMax /= mixer->motorMixRange;
            mixMin /= mixer->motorMixRange;
        }

        // Adjust throttle to keep all motors in valid range
        // Lower bound: throttle must be >= -mixMin (so lowest motor >= 0)
        // Upper bound: throttle must be <= 1 - mixMax (so highest motor <= 1)
        adjustedThrottle = constrainf(adjustedThrottle, -mixMin, 1.0f - mixMax);
    } else {
        // Without airmode, only limit throttle at top end
        // At low throttle, PID authority is reduced
        if (mixer->throttle < 0.5f) {
            // Scale mix authority based on available throttle headroom
            float mixScale = mixer->throttle * 2.0f;  // 0 at 0 throttle, 1 at 50%
            for (uint8_t i = 0; i < mixer->motorCount; i++) {
                motorMix[i] *= mixScale * 0.5f;
            }
        }
        adjustedThrottle = constrainf(adjustedThrottle, 0.0f, 1.0f - mixMax);
    }

    // ==================================================================
    // Step 3: Calculate final motor outputs
    // ==================================================================
    const float motorRange = mixer->motorOutputHigh - mixer->motorOutputLow;
    const float idleOffset = mixer->motorOutputIdle * motorRange;

    for (uint8_t i = 0; i < mixer->motorCount; i++) {
        // Combine throttle and PID mix
        float output = adjustedThrottle * mixer->motors[i].throttle + motorMix[i];

        // Scale to motor output range
        output = mixer->motorOutputLow + idleOffset + output * (motorRange - idleOffset);

        // Constrain to valid range
        mixer->motorOutput[i] = constrainf(output, mixer->motorOutputLow, mixer->motorOutputHigh);
    }
}

float mixerGetMotorOutput(const mixer_t *mixer, uint8_t motor)
{
    if (motor < mixer->motorCount) {
        return mixer->motorOutput[motor];
    }
    return 0.0f;
}

float mixerGetMixRange(const mixer_t *mixer)
{
    return mixer->motorMixRange;
}

bool mixerAreMotorsSaturated(const mixer_t *mixer)
{
    return mixer->motorMixRange > 1.0f;
}

uint8_t mixerGetMotorCount(const mixer_t *mixer)
{
    return mixer->motorCount;
}

const char* mixerGetTypeName(mixerType_e type)
{
    if (type < MIXER_TYPE_COUNT) {
        return mixerTypeNames[type];
    }
    return "Unknown";
}
