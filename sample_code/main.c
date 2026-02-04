/*
 * Filter, PID, and Scheduler demonstration program
 *
 * Demonstrates:
 * - Digital filters: PT1/PT2/PT3, Biquad
 * - PID controller: P, I, D, F terms
 * - Task scheduler: Priority-based cooperative scheduling
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <time.h>

#include "platform.h"
#include "maths.h"
#include "filter.h"
#include "pid.h"
#include "scheduler.h"
#include "mixer.h"

// Simulated loop rate: 8kHz (125us period) - typical for Betaflight
#define LOOP_RATE_HZ    8000
#define LOOP_TIME_S     (1.0f / LOOP_RATE_HZ)
#define LOOP_TIME_US    125

//==============================================================================
// Simulated time (for scheduler demo)
//==============================================================================

static timeUs_t simulatedTimeUs = 0;

timeUs_t microsISR(void)
{
    return simulatedTimeUs;
}

static void advanceTime(timeUs_t deltaUs)
{
    simulatedTimeUs += deltaUs;
}

//==============================================================================
// Simulated quadcopter dynamics for PID testing
//==============================================================================

typedef struct {
    float position;
    float velocity;
    float inertia;
    float damping;
} quadDynamics_t;

void quadInit(quadDynamics_t *quad)
{
    quad->position = 0.0f;
    quad->velocity = 0.0f;
    quad->inertia = 0.01f;
    quad->damping = 0.1f;
}

float quadStep(quadDynamics_t *quad, float torque, float dT)
{
    float acceleration = torque / quad->inertia;
    acceleration -= quad->damping * quad->velocity;
    quad->velocity += acceleration * dT;
    quad->position += quad->velocity * dT;
    return quad->velocity;
}

//==============================================================================
// Filter demonstrations
//==============================================================================

float generateNoisySignal(int sample, float noiseLevel)
{
    float t = sample * LOOP_TIME_S;
    float step = (t > 0.1f) ? 100.0f : 0.0f;
    float vibration = 10.0f * sinf(2.0f * M_PIf * 50.0f * t);
    float noise = noiseLevel * ((float)rand() / RAND_MAX - 0.5f) * 2.0f;
    return step + vibration + noise;
}

void demonstratePTFilters(void)
{
    printf("\n=== PT1/PT2/PT3 Low-Pass Filter Comparison ===\n");
    printf("Cutoff: 100Hz, Sample rate: 8kHz\n\n");

    pt1Filter_t pt1;
    pt2Filter_t pt2;
    pt3Filter_t pt3;

    float cutoffHz = 100.0f;

    pt1FilterInit(&pt1, pt1FilterGain(cutoffHz, LOOP_TIME_S));
    pt2FilterInit(&pt2, pt2FilterGain(cutoffHz, LOOP_TIME_S));
    pt3FilterInit(&pt3, pt3FilterGain(cutoffHz, LOOP_TIME_S));

    printf("Sample | Input    | PT1      | PT2      | PT3\n");
    printf("-------|----------|----------|----------|----------\n");

    for (int i = 0; i < 2000; i++) {
        float input = generateNoisySignal(i, 5.0f);
        float out1 = pt1FilterApply(&pt1, input);
        float out2 = pt2FilterApply(&pt2, input);
        float out3 = pt3FilterApply(&pt3, input);

        if (i % 200 == 0) {
            printf("%5d  | %8.2f | %8.2f | %8.2f | %8.2f\n",
                   i, input, out1, out2, out3);
        }
    }
}

//==============================================================================
// PID demonstrations
//==============================================================================

void demonstratePidStepResponse(void)
{
    printf("\n=== PID Controller Step Response ===\n");
    printf("Setpoint: 0 -> 200 deg/s at t=0.1s\n\n");

    pidController_t pid;
    quadDynamics_t quad;

    pidInit(&pid, LOOP_RATE_HZ);
    quadInit(&quad);
    pidSetGains(&pid, AXIS_ROLL, 45, 80, 30, 120);
    pidSetDtermFilter(&pid, FILTER_PT1, 100.0f);

    printf("Time(s) | Setpoint | GyroRate |   P    |   I    |   D    |  Sum\n");
    printf("--------|----------|----------|--------|--------|--------|--------\n");

    float setpoint = 0.0f;

    for (int i = 0; i < 4000; i++) {
        float t = i * LOOP_TIME_S;
        if (t >= 0.1f) setpoint = 200.0f;

        float gyroRate = quad.velocity;
        float pidOutput = pidCalculate(&pid, AXIS_ROLL, setpoint, gyroRate);
        quadStep(&quad, pidOutput * 0.001f, LOOP_TIME_S);

        if (i % 400 == 0) {
            printf("%7.4f | %8.1f | %8.1f | %6.1f | %6.1f | %6.1f | %6.1f\n",
                   t, setpoint, gyroRate,
                   pidGetP(&pid, AXIS_ROLL),
                   pidGetI(&pid, AXIS_ROLL),
                   pidGetD(&pid, AXIS_ROLL),
                   pidGetSum(&pid, AXIS_ROLL));
        }
    }
}

//==============================================================================
// Scheduler demonstrations
//==============================================================================

// Simulated task execution times (microseconds)
static int gyroExecCount = 0;
static int rxExecCount = 0;
static int osdExecCount = 0;
static int serialExecCount = 0;
static int batteryExecCount = 0;

// Simulated gyro/PID task (realtime, 8kHz)
void taskGyro(timeUs_t currentTimeUs)
{
    UNUSED(currentTimeUs);
    gyroExecCount++;
    // Simulate 30us execution time
    advanceTime(30);
}

// Simulated RX task (event-driven, ~50Hz when data available)
static timeUs_t lastRxDataTime = 0;

bool checkRxData(timeUs_t currentTimeUs, timeDelta_t deltaTimeUs)
{
    UNUSED(deltaTimeUs);
    // Simulate RX data arriving at ~150Hz (faster than task rate)
    if (currentTimeUs - lastRxDataTime > 6666) {
        lastRxDataTime = currentTimeUs;
        return true;
    }
    return false;
}

void taskRx(timeUs_t currentTimeUs)
{
    UNUSED(currentTimeUs);
    rxExecCount++;
    // Simulate 40us execution time
    advanceTime(40);
}

// Simulated OSD task (time-driven, 60Hz)
void taskOsd(timeUs_t currentTimeUs)
{
    UNUSED(currentTimeUs);
    osdExecCount++;
    // Simulate 25us execution time
    advanceTime(25);
}

// Simulated serial task (time-driven, 100Hz)
void taskSerial(timeUs_t currentTimeUs)
{
    UNUSED(currentTimeUs);
    serialExecCount++;
    // Simulate 15us execution time (but occasional spikes)
    if ((serialExecCount % 20) == 0) {
        advanceTime(50);  // Occasional longer execution
    } else {
        advanceTime(15);
    }
}

// Simulated battery task (time-driven, 50Hz)
void taskBattery(timeUs_t currentTimeUs)
{
    UNUSED(currentTimeUs);
    batteryExecCount++;
    advanceTime(10);
}

// Task configurations
static const taskConfig_t gyroConfig = {
    .taskName = "GYRO/PID",
    .taskFunc = taskGyro,
    .checkFunc = NULL,
    .desiredPeriodUs = LOOP_TIME_US,  // 8kHz
    .staticPriority = TASK_PRIORITY_REALTIME
};

static taskConfig_t rxConfig = {
    .taskName = "RX",
    .taskFunc = taskRx,
    .checkFunc = checkRxData,  // Event-driven
    .desiredPeriodUs = TASK_PERIOD_HZ(150),
    .staticPriority = TASK_PRIORITY_HIGH
};

static taskConfig_t osdConfig = {
    .taskName = "OSD",
    .taskFunc = taskOsd,
    .checkFunc = NULL,
    .desiredPeriodUs = TASK_PERIOD_HZ(60),
    .staticPriority = TASK_PRIORITY_LOW
};

static taskConfig_t serialConfig = {
    .taskName = "SERIAL",
    .taskFunc = taskSerial,
    .checkFunc = NULL,
    .desiredPeriodUs = TASK_PERIOD_HZ(100),
    .staticPriority = TASK_PRIORITY_MEDIUM
};

static taskConfig_t batteryConfig = {
    .taskName = "BATTERY",
    .taskFunc = taskBattery,
    .checkFunc = NULL,
    .desiredPeriodUs = TASK_PERIOD_HZ(50),
    .staticPriority = TASK_PRIORITY_MEDIUM
};

void demonstrateScheduler(void)
{
    printf("\n=== Task Scheduler Demo ===\n");
    printf("Simulating 100ms of flight controller operation\n");
    printf("Realtime task: GYRO/PID at 8kHz (125us period)\n");
    printf("Other tasks compete for remaining time\n\n");

    // Reset
    simulatedTimeUs = 0;
    lastRxDataTime = 0;
    gyroExecCount = rxExecCount = osdExecCount = serialExecCount = batteryExecCount = 0;

    // Initialize scheduler with 8kHz realtime period
    schedulerInit(LOOP_TIME_US);

    // Register tasks
    taskId_t gyroId = schedulerRegisterTask(&gyroConfig);
    taskId_t rxId = schedulerRegisterTask(&rxConfig);
    taskId_t osdId = schedulerRegisterTask(&osdConfig);
    taskId_t serialId = schedulerRegisterTask(&serialConfig);
    taskId_t batteryId = schedulerRegisterTask(&batteryConfig);

    // Enable all tasks
    schedulerSetTaskEnabled(gyroId, true);
    schedulerSetTaskEnabled(rxId, true);
    schedulerSetTaskEnabled(osdId, true);
    schedulerSetTaskEnabled(serialId, true);
    schedulerSetTaskEnabled(batteryId, true);

    printf("Registered tasks:\n");
    printf("  - GYRO/PID: Realtime @ 8000Hz\n");
    printf("  - RX: Event-driven, HIGH priority\n");
    printf("  - SERIAL: Time-driven @ 100Hz, MEDIUM priority\n");
    printf("  - BATTERY: Time-driven @ 50Hz, MEDIUM priority\n");
    printf("  - OSD: Time-driven @ 60Hz, LOW priority\n\n");

    // Simulate 100ms (100,000us)
    timeUs_t endTimeUs = 100000;

    printf("Running scheduler for 100ms...\n\n");

    while (simulatedTimeUs < endTimeUs) {
        schedulerRun(simulatedTimeUs);
        // Small time advance if nothing happened (idle)
        advanceTime(1);
    }

    // Print results
    printf("Task Execution Summary:\n");
    printf("  Task      | Expected | Actual | Rate (Hz)\n");
    printf("  ----------|----------|--------|----------\n");
    printf("  GYRO/PID  |   %5d  | %5d  | %8.1f\n",
           800, gyroExecCount, gyroExecCount * 10000.0f);
    printf("  RX        |   %5d  | %5d  | %8.1f\n",
           15, rxExecCount, rxExecCount * 10000.0f);
    printf("  SERIAL    |   %5d  | %5d  | %8.1f\n",
           10, serialExecCount, serialExecCount * 10000.0f);
    printf("  BATTERY   |   %5d  | %5d  | %8.1f\n",
           5, batteryExecCount, batteryExecCount * 10000.0f);
    printf("  OSD       |   %5d  | %5d  | %8.1f\n",
           6, osdExecCount, osdExecCount * 10000.0f);

    // Print detailed stats
    extern void schedulerPrintStatus(void);
    schedulerPrintStatus();
}

void demonstrateSchedulerConcepts(void)
{
    printf("\n=== Scheduler Key Concepts ===\n\n");

    printf("1. COOPERATIVE (NON-PREEMPTIVE) SCHEDULING\n");
    printf("   - Tasks run to completion, not interrupted\n");
    printf("   - Each task must be short to meet realtime deadlines\n");
    printf("   - Long tasks split into state machines\n\n");

    printf("2. PRIORITY + AGING\n");
    printf("   - staticPriority: Base priority (HIGH=5, LOW=1)\n");
    printf("   - dynamicPriority = staticPriority * agePeriods\n");
    printf("   - Aging prevents starvation of low-priority tasks\n\n");

    printf("   Example:\n");
    printf("   | Task    | Static | Age | Dynamic | Selected |\n");
    printf("   |---------|--------|-----|---------|----------|\n");
    printf("   | Serial  |   3    |  1  |    3    |          |\n");
    printf("   | OSD     |   2    |  4  |    8    |   <--    |\n");
    printf("   | Battery |   3    |  2  |    6    |          |\n\n");

    printf("3. TIME BUDGET MANAGEMENT\n");
    printf("   - Realtime task (GYRO/PID) has fixed period (125us @ 8kHz)\n");
    printf("   - Other tasks fit in remaining time\n");
    printf("   - Task only scheduled if: execTime < timeUntilDeadline - margin\n\n");

    printf("   Timeline example (125us period):\n");
    printf("   |<------ 125us period ------>|\n");
    printf("   |GYRO|  RX |SERIAL|  idle    |GYRO| ...\n");
    printf("   | 30 |  40 |  15  |    40    | 30 |\n\n");

    printf("4. EVENT-DRIVEN vs TIME-DRIVEN\n");
    printf("   - Time-driven: Run every N microseconds (OSD, BATTERY)\n");
    printf("   - Event-driven: checkFunc() returns true when ready (RX)\n");
    printf("   - Event-driven is more responsive to external data\n\n");

    printf("5. EXECUTION TIME TRACKING\n");
    printf("   - Scheduler tracks actual execution time of each task\n");
    printf("   - Used to predict if task will fit in time budget\n");
    printf("   - Max time decays slowly to handle occasional spikes\n");
}

//==============================================================================
// Mixer demonstrations
//==============================================================================

void demonstrateMixerBasics(void)
{
    printf("\n=== Motor Mixer Demo ===\n");
    printf("Quad X configuration - converting PID outputs to motor commands\n\n");

    mixer_t mixer;
    mixerInit(&mixer, MIXER_QUAD_X);
    mixerSetAirmode(&mixer, true);
    mixerSetIdlePercent(&mixer, 4.0f);

    printf("Mixer type: %s, Motors: %d\n\n",
           mixerGetTypeName(mixer.type), mixerGetMotorCount(&mixer));

    // Test 1: Hover (throttle only)
    printf("Test 1: Hover - 50%% throttle, no PID output\n");
    mixerCalculate(&mixer, 0.5f, 0.0f, 0.0f, 0.0f);
    printf("  Motor outputs: M1=%.3f M2=%.3f M3=%.3f M4=%.3f\n",
           mixerGetMotorOutput(&mixer, 0),
           mixerGetMotorOutput(&mixer, 1),
           mixerGetMotorOutput(&mixer, 2),
           mixerGetMotorOutput(&mixer, 3));
    printf("  (All motors equal - balanced hover)\n\n");

    // Test 2: Roll right
    printf("Test 2: Roll right - 50%% throttle, roll PID = +200\n");
    mixerCalculate(&mixer, 0.5f, 200.0f, 0.0f, 0.0f);
    printf("  Motor outputs: M1=%.3f M2=%.3f M3=%.3f M4=%.3f\n",
           mixerGetMotorOutput(&mixer, 0),
           mixerGetMotorOutput(&mixer, 1),
           mixerGetMotorOutput(&mixer, 2),
           mixerGetMotorOutput(&mixer, 3));
    printf("  (M1,M2 decreased, M3,M4 increased for right roll)\n\n");

    // Test 3: Pitch forward
    printf("Test 3: Pitch forward - 50%% throttle, pitch PID = +200\n");
    mixerCalculate(&mixer, 0.5f, 0.0f, 200.0f, 0.0f);
    printf("  Motor outputs: M1=%.3f M2=%.3f M3=%.3f M4=%.3f\n",
           mixerGetMotorOutput(&mixer, 0),
           mixerGetMotorOutput(&mixer, 1),
           mixerGetMotorOutput(&mixer, 2),
           mixerGetMotorOutput(&mixer, 3));
    printf("  (M2,M4 increased, M1,M3 decreased for forward pitch)\n\n");

    // Test 4: Yaw right
    printf("Test 4: Yaw right - 50%% throttle, yaw PID = +200\n");
    mixerCalculate(&mixer, 0.5f, 0.0f, 0.0f, 200.0f);
    printf("  Motor outputs: M1=%.3f M2=%.3f M3=%.3f M4=%.3f\n",
           mixerGetMotorOutput(&mixer, 0),
           mixerGetMotorOutput(&mixer, 1),
           mixerGetMotorOutput(&mixer, 2),
           mixerGetMotorOutput(&mixer, 3));
    printf("  (CW motors increased, CCW decreased for right yaw)\n\n");

    // Test 5: Combined maneuver
    printf("Test 5: Combined - 60%% throttle, roll=100, pitch=100, yaw=50\n");
    mixerCalculate(&mixer, 0.6f, 100.0f, 100.0f, 50.0f);
    printf("  Motor outputs: M1=%.3f M2=%.3f M3=%.3f M4=%.3f\n",
           mixerGetMotorOutput(&mixer, 0),
           mixerGetMotorOutput(&mixer, 1),
           mixerGetMotorOutput(&mixer, 2),
           mixerGetMotorOutput(&mixer, 3));
    printf("  Mix range: %.3f\n", mixerGetMixRange(&mixer));
}

void demonstrateAirmode(void)
{
    printf("\n=== Airmode Demo ===\n");
    printf("Comparing behavior at zero throttle with/without airmode\n\n");

    mixer_t mixer;

    // Without airmode
    mixerInit(&mixer, MIXER_QUAD_X);
    mixerSetAirmode(&mixer, false);
    mixerSetIdlePercent(&mixer, 4.0f);

    printf("WITHOUT Airmode (zero throttle, roll PID = +300):\n");
    mixerCalculate(&mixer, 0.0f, 300.0f, 0.0f, 0.0f);
    printf("  Motor outputs: M1=%.3f M2=%.3f M3=%.3f M4=%.3f\n",
           mixerGetMotorOutput(&mixer, 0),
           mixerGetMotorOutput(&mixer, 1),
           mixerGetMotorOutput(&mixer, 2),
           mixerGetMotorOutput(&mixer, 3));
    printf("  -> Limited PID authority - motors stay near idle\n\n");

    // With airmode
    mixerInit(&mixer, MIXER_QUAD_X);
    mixerSetAirmode(&mixer, true);
    mixerSetIdlePercent(&mixer, 4.0f);

    printf("WITH Airmode (zero throttle, roll PID = +300):\n");
    mixerCalculate(&mixer, 0.0f, 300.0f, 0.0f, 0.0f);
    printf("  Motor outputs: M1=%.3f M2=%.3f M3=%.3f M4=%.3f\n",
           mixerGetMotorOutput(&mixer, 0),
           mixerGetMotorOutput(&mixer, 1),
           mixerGetMotorOutput(&mixer, 2),
           mixerGetMotorOutput(&mixer, 3));
    printf("  -> Full PID authority - throttle shifted up to allow differential\n\n");

    printf("Airmode key insight:\n");
    printf("  - Without airmode: at 0 throttle, motors are at idle, can only go lower\n");
    printf("  - With airmode: mixer can increase throttle to allow motors to go higher\n");
    printf("  - Essential for flips/rolls where throttle may hit zero\n");
}

void demonstrateMixerTypes(void)
{
    printf("\n=== Mixer Types Comparison ===\n\n");

    mixerType_e types[] = {MIXER_QUAD_X, MIXER_QUAD_PLUS, MIXER_HEX_X, MIXER_TRI};
    int numTypes = sizeof(types) / sizeof(types[0]);

    for (int t = 0; t < numTypes; t++) {
        mixer_t mixer;
        mixerInit(&mixer, types[t]);
        mixerSetAirmode(&mixer, true);

        printf("%s (%d motors):\n", mixerGetTypeName(types[t]),
               mixerGetMotorCount(&mixer));

        // Show hover
        mixerCalculate(&mixer, 0.5f, 0.0f, 0.0f, 0.0f);
        printf("  Hover (50%% throttle): ");
        for (uint8_t i = 0; i < mixerGetMotorCount(&mixer); i++) {
            printf("M%d=%.2f ", i+1, mixerGetMotorOutput(&mixer, i));
        }
        printf("\n");

        // Show roll
        mixerCalculate(&mixer, 0.5f, 200.0f, 0.0f, 0.0f);
        printf("  Roll right (+200):    ");
        for (uint8_t i = 0; i < mixerGetMotorCount(&mixer); i++) {
            printf("M%d=%.2f ", i+1, mixerGetMotorOutput(&mixer, i));
        }
        printf("\n\n");
    }
}

void demonstrateMixerConcepts(void)
{
    printf("\n=== Mixer Key Concepts ===\n\n");

    printf("1. MIXING MATRIX\n");
    printf("   Each motor output = throttle*T + roll*R + pitch*P + yaw*Y\n\n");
    printf("   Quad X mixing coefficients:\n");
    printf("   | Motor | Position    |  T  |  R  |  P  |  Y  |\n");
    printf("   |-------|-------------|-----|-----|-----|-----|\n");
    printf("   | M1    | Rear-Right  |  1  | -1  | -1  | -1  |\n");
    printf("   | M2    | Front-Right |  1  | -1  | +1  | +1  |\n");
    printf("   | M3    | Rear-Left   |  1  | +1  | -1  | +1  |\n");
    printf("   | M4    | Front-Left  |  1  | +1  | +1  | -1  |\n\n");

    printf("2. MOTOR NUMBERING (looking from above, front is up)\n");
    printf("        Front\n");
    printf("     4 (CCW)   2 (CW)\n");
    printf("          \\ /\n");
    printf("           X\n");
    printf("          / \\\n");
    printf("     3 (CW)   1 (CCW)\n");
    printf("        Rear\n\n");

    printf("3. YAW TORQUE\n");
    printf("   - CCW motors (1,4): spinning CCW creates CW reaction torque\n");
    printf("   - CW motors (2,3): spinning CW creates CCW reaction torque\n");
    printf("   - To yaw right: increase CW motors, decrease CCW motors\n\n");

    printf("4. AIRMODE\n");
    printf("   Problem: At 0%% throttle, motors at idle, no room to go lower\n");
    printf("   Solution: Shift all motors up to allow differential\n");
    printf("   Example: PID wants M1=-0.1, M3=+0.1\n");
    printf("            Shift by +0.1: M1=0, M3=+0.2 (valid!)\n\n");

    printf("5. MOTOR SATURATION\n");
    printf("   When PID demands exceed what motors can deliver:\n");
    printf("   - Mix range > 1.0 indicates saturation\n");
    printf("   - Mixer normalizes to prevent clipping\n");
    printf("   - PID uses this to reduce I-term (anti-windup)\n");
}

//==============================================================================
// Main
//==============================================================================

int main(void)
{
    printf("Betaflight Filter, PID, Scheduler & Mixer Demonstration\n");
    printf("========================================================\n");

    srand(42);

    // Filter demo
    demonstratePTFilters();

    // PID demo
    demonstratePidStepResponse();

    // Scheduler demos
    demonstrateScheduler();
    demonstrateSchedulerConcepts();

    // Mixer demos
    demonstrateMixerBasics();
    demonstrateAirmode();
    demonstrateMixerTypes();
    demonstrateMixerConcepts();

    printf("\n=== Summary ===\n");
    printf("\nKey Flight Controller Components:\n");
    printf("  1. Filters: Remove noise from gyro/accelerometer signals\n");
    printf("  2. PID: Control loop to achieve desired rotation rates\n");
    printf("  3. Scheduler: Ensure realtime tasks meet deadlines\n");
    printf("  4. Mixer: Convert PID outputs to individual motor commands\n");

    printf("\nTypical 8kHz Loop:\n");
    printf("  - Gyro read + filter: ~30us\n");
    printf("  - PID calculation: ~10us\n");
    printf("  - Mixer + motor output: ~5us\n");
    printf("  - Remaining ~80us for other tasks\n");

    printf("\nData Flow:\n");
    printf("  RC Input -> Setpoint -> PID(error) -> Mixer -> Motors\n");
    printf("                ^                         |\n");
    printf("                |                         v\n");
    printf("              Gyro <- Filter <- Sensor Reading\n");

    return 0;
}
