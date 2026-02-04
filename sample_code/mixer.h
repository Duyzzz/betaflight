/*
 * Motor Mixer for flight controller
 * Simplified version based on Betaflight's src/main/flight/mixer.c
 *
 * The mixer converts PID controller outputs (roll, pitch, yaw) plus throttle
 * into individual motor commands. Each motor configuration (quad X, quad +, etc.)
 * has a mixing matrix that determines how each axis affects each motor.
 *
 * Key concepts:
 * - Mixing matrix: coefficients for throttle, roll, pitch, yaw per motor
 * - Airmode: allows full PID authority even at zero throttle
 * - Output limiting: prevents motor saturation by scaling or shifting
 */

#pragma once

#include <stdint.h>
#include <stdbool.h>

// Maximum supported motors
#define MAX_MOTORS 8

// Motor output range (normalized 0.0 - 1.0)
#define MOTOR_OUTPUT_MIN 0.0f
#define MOTOR_OUTPUT_MAX 1.0f

/*
 * Mixer types (motor configurations)
 */
typedef enum {
    MIXER_QUAD_X = 0,   // Quad X configuration (most common)
    MIXER_QUAD_PLUS,    // Quad + configuration
    MIXER_HEX_X,        // Hexacopter X
    MIXER_OCTO_X,       // Octocopter X
    MIXER_TRI,          // Tricopter (requires servo for yaw)
    MIXER_CUSTOM,       // User-defined mixing
    MIXER_TYPE_COUNT
} mixerType_e;

/*
 * Motor mixing coefficients for one motor
 *
 * The output for each motor is:
 *   motorOutput = throttle * throttle + roll * rollPID + pitch * pitchPID + yaw * yawPID
 *
 * For a standard quadcopter (looking from above, front is up):
 *
 *   Quad X:          Quad +:
 *     4   2             4
 *      \ /              |
 *       X          3----+----1
 *      / \              |
 *     3   1             2
 *
 * Motor 1 (front-right): throttle=1, roll=-1, pitch=+1, yaw=-1
 * Motor 2 (rear-right):  throttle=1, roll=-1, pitch=-1, yaw=+1
 * etc.
 */
typedef struct {
    float throttle;     // Throttle coefficient (typically 1.0)
    float roll;         // Roll coefficient (-1, 0, or +1)
    float pitch;        // Pitch coefficient (-1, 0, or +1)
    float yaw;          // Yaw coefficient (-1 or +1)
} motorMixer_t;

/*
 * Mixer state
 */
typedef struct {
    // Configuration
    mixerType_e type;               // Mixer type
    uint8_t motorCount;             // Number of motors
    motorMixer_t motors[MAX_MOTORS]; // Mixing coefficients per motor
    bool yawReversed;               // Reverse yaw direction

    // Input scaling
    float pidSumLimit;              // Max PID sum (default 500)
    float pidMixerScaling;          // Scale factor for PID to mixer (default 1000)

    // Output range
    float motorOutputLow;           // Minimum motor output (0.0)
    float motorOutputHigh;          // Maximum motor output (1.0)
    float motorOutputIdle;          // Idle motor output (e.g., 0.04 = 4%)

    // Airmode
    bool airmodeEnabled;            // Allow throttle adjustment for PID authority

    // Output
    float motorOutput[MAX_MOTORS];  // Final motor outputs (0.0 - 1.0)

    // State tracking
    float motorMixRange;            // Range of PID mix (for anti-windup)
    float throttle;                 // Current throttle (0.0 - 1.0)
} mixer_t;

/*
 * Initialize mixer with specified type
 *
 * @param mixer     Mixer state
 * @param type      Mixer type (MIXER_QUAD_X, etc.)
 */
void mixerInit(mixer_t *mixer, mixerType_e type);

/*
 * Set custom motor mix coefficients
 *
 * @param mixer     Mixer state
 * @param motor     Motor index (0 to motorCount-1)
 * @param throttle  Throttle coefficient
 * @param roll      Roll coefficient
 * @param pitch     Pitch coefficient
 * @param yaw       Yaw coefficient
 */
void mixerSetMotor(mixer_t *mixer, uint8_t motor,
                   float throttle, float roll, float pitch, float yaw);

/*
 * Enable or disable airmode
 *
 * Airmode allows the mixer to adjust throttle to maintain PID authority
 * even at zero throttle command. Essential for aerobatic flight.
 *
 * @param mixer     Mixer state
 * @param enabled   True to enable airmode
 */
void mixerSetAirmode(mixer_t *mixer, bool enabled);

/*
 * Set motor idle percentage
 *
 * @param mixer         Mixer state
 * @param idlePercent   Idle motor output (0-100, typical 4-8%)
 */
void mixerSetIdlePercent(mixer_t *mixer, float idlePercent);

/*
 * Calculate motor outputs from PID and throttle
 *
 * This is the main mixing function. It:
 * 1. Combines throttle with PID outputs using the mixing matrix
 * 2. Applies airmode adjustments if enabled
 * 3. Constrains outputs to valid range
 *
 * @param mixer     Mixer state
 * @param throttle  Throttle command (0.0 - 1.0)
 * @param rollPID   Roll PID output
 * @param pitchPID  Pitch PID output
 * @param yawPID    Yaw PID output
 */
void mixerCalculate(mixer_t *mixer, float throttle,
                    float rollPID, float pitchPID, float yawPID);

/*
 * Get motor output
 *
 * @param mixer     Mixer state
 * @param motor     Motor index (0 to motorCount-1)
 * @return          Motor output (0.0 - 1.0)
 */
float mixerGetMotorOutput(const mixer_t *mixer, uint8_t motor);

/*
 * Get motor mix range (for anti-windup)
 *
 * Returns the range of PID mix before limiting. Values > 1.0 indicate
 * motor saturation (some motors would be clipped).
 *
 * @param mixer     Mixer state
 * @return          Motor mix range
 */
float mixerGetMixRange(const mixer_t *mixer);

/*
 * Check if motors are saturated
 *
 * @param mixer     Mixer state
 * @return          True if any motor output was clipped
 */
bool mixerAreMotorsSaturated(const mixer_t *mixer);

/*
 * Get motor count for current mixer type
 *
 * @param mixer     Mixer state
 * @return          Number of motors
 */
uint8_t mixerGetMotorCount(const mixer_t *mixer);

/*
 * Get mixer type name
 *
 * @param type      Mixer type
 * @return          String name of mixer type
 */
const char* mixerGetTypeName(mixerType_e type);
