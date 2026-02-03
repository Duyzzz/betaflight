# Betaflight Scheduler

This document describes the cooperative, gyro-driven scheduler that manages task execution in Betaflight.

## Table of Contents

- [Overview](#overview)
- [Core Loop](#core-loop)
- [Task Priorities](#task-priorities)
- [Realtime Task Synchronization](#realtime-task-synchronization)
- [Non-Realtime Task Selection](#non-realtime-task-selection)
- [Execution Flow](#execution-flow)
- [Deep Dive: Key Mechanisms](#deep-dive-key-mechanisms)
  - [Active Polling (Busy Wait)](#active-polling-busy-wait)
  - [Conditional Task Execution](#conditional-task-execution)
  - [Timing Skew Correction](#timing-skew-correction)
  - [getCycleCounter() and DWT](#getcyclecounter-and-dwt)
- [CPU Load Management](#cpu-load-management)
- [Task Timing Estimation](#task-timing-estimation)
- [Source File Reference](#source-file-reference)

---

## Overview

The Betaflight scheduler is a **gyro-driven cooperative scheduler** designed to:

1. **Guarantee realtime execution** - GYRO, FILTER, and PID tasks always run at precise intervals
2. **Maximize CPU utilization** - Non-realtime tasks fill remaining time
3. **Prevent starvation** - Aging mechanism ensures all tasks eventually run
4. **Adapt dynamically** - Execution time estimates adjust to actual performance

Unlike preemptive schedulers, tasks run to completion without interruption. The scheduler relies on tasks being well-behaved and returning quickly.

---

## Core Loop

The scheduler synchronizes to the gyro sample rate (typically 8kHz = 125µs period):

```
┌─────────────────────────────────────────────────────────────────┐
│                    One Gyro Cycle (125µs @ 8kHz)                │
├─────────────────────────────────────────────────────────────────┤
│  [GYRO]  [FILTER]  [PID]  │  [Available for other tasks]  │WAIT│
│  ←── Realtime Tasks ────→ │  ←── Non-realtime window ───→ │    │
│        ~40-60µs           │         ~50-70µs              │~5µs│
└─────────────────────────────────────────────────────────────────┘
        │                              │                       │
        │                              │                       └── Active polling
        │                              │                           until next cycle
        │                              │
        │                              └── Schedule tasks that fit
        │                                  in remaining time
        │
        └── Always execute, highest priority
```

### Cycle Breakdown

| Phase | Duration | Description |
|-------|----------|-------------|
| Realtime tasks | ~40-60µs | GYRO → FILTER → PID execute unconditionally |
| Non-realtime window | ~50-70µs | Other tasks scheduled based on priority and fit |
| Guard margin | 3-6µs | Buffer to prevent overrun into next cycle |
| Active wait | Variable | Poll until next gyro cycle boundary |

---

## Task Priorities

### Priority Levels

Defined in `scheduler.h:62-70`:

```c
typedef enum {
    TASK_PRIORITY_REALTIME = -1,      // GYRO, FILTER, PID only
    TASK_PRIORITY_LOWEST = 1,
    TASK_PRIORITY_LOW = 2,
    TASK_PRIORITY_MEDIUM = 3,
    TASK_PRIORITY_MEDIUM_HIGH = 4,
    TASK_PRIORITY_HIGH = 5,
    TASK_PRIORITY_MAX = 255
} taskPriority_e;
```

### Task Assignments

| Task | Priority | Period | Purpose |
|------|----------|--------|---------|
| GYRO | REALTIME | 125µs | Read gyro sensor |
| FILTER | REALTIME | 125µs | Apply gyro filters |
| PID | REALTIME | 125µs | PID controller |
| RX | HIGH | ~30ms | Receive RC data |
| DISPATCH | HIGH | 1ms | Event dispatch |
| ACCEL | MEDIUM | 1ms | Read accelerometer |
| ATTITUDE | MEDIUM | 10ms | IMU sensor fusion |
| SERIAL | LOW | 10ms | Serial communication |
| OSD | LOW | ~33ms | On-screen display |
| GPS | MEDIUM | 10ms | GPS processing |
| TELEMETRY | LOW | 4ms | Telemetry output |

### Dynamic Priority

Non-realtime tasks use dynamic priority based on aging:

```
dynamicPriority = 1 + staticPriority × taskAgePeriods

where:
  taskAgePeriods = (currentTime - lastExecutedTime) / desiredPeriod
```

A task that hasn't run for 3× its desired period has 3× higher dynamic priority. This prevents starvation of lower-priority tasks.

---

## Realtime Task Synchronization

The three realtime tasks (GYRO, FILTER, PID) are synchronized using a counter-based system.

### Counter Mechanism

```c
// core.c:1347-1372
static uint8_t pidUpdateCounter;

void taskGyroSample(timeUs_t currentTimeUs) {
    gyroUpdate();
    if (pidUpdateCounter % activePidLoopDenom == 0) {
        pidUpdateCounter = 0;
    }
    pidUpdateCounter++;
}

bool gyroFilterReady(void) {
    return (pidUpdateCounter % activePidLoopDenom == 0);
}

bool pidLoopReady(void) {
    return ((pidUpdateCounter % activePidLoopDenom) == (activePidLoopDenom / 2));
}
```

### Execution Timing

With `activePidLoopDenom = 1` (default):
- GYRO runs every cycle
- FILTER runs every cycle (when `gyroFilterReady()` returns true)
- PID runs every cycle (when `pidLoopReady()` returns true)

With `activePidLoopDenom = 2`:
- GYRO runs at 8kHz
- FILTER runs at 4kHz
- PID runs at 4kHz (offset by half a gyro cycle from FILTER)

### Scheduler Integration

```c
// scheduler.c:554-561
schedulerExecuteTask(gyroTask, currentTimeUs);

if (gyroFilterReady()) {
    schedulerExecuteTask(getTask(TASK_FILTER), currentTimeUs);
}

if (pidLoopReady()) {
    schedulerExecuteTask(getTask(TASK_PID), currentTimeUs);
}
```

---

## Non-Realtime Task Selection

After realtime tasks complete, the scheduler selects non-realtime tasks.

### Selection Algorithm

```c
// scheduler.c:703-750 (simplified)
for (task = queueFirst(); task != NULL; task = queueNext()) {
    if (task->priority == TASK_PRIORITY_REALTIME) {
        continue;  // Skip realtime tasks
    }

    // Calculate dynamic priority
    taskAgePeriods = (now - task->lastExecutedAt) / task->desiredPeriod;
    dynamicPriority = 1 + task->staticPriority * taskAgePeriods;

    // Check if task fits in remaining time
    taskRequiredTime = task->anticipatedExecutionTime + taskGuardCycles;

    if (taskRequiredTime < remainingTime) {
        if (dynamicPriority > selectedPriority) {
            selectedTask = task;
            selectedPriority = dynamicPriority;
        }
    }
}

if (selectedTask) {
    execute(selectedTask);
}
```

### Task Queue

Tasks are stored in a priority-ordered queue:

```c
// Queue operations (scheduler.c:139-199)
queueAdd(task)      // Insert by static priority
queueRemove(task)   // Remove from queue
queueFirst()        // Get highest priority task
queueNext()         // Iterate to next task
```

### Starvation Prevention

If a task hasn't run for too long (`taskAgePeriods > TASK_AGE_EXPEDITE_COUNT`), its required time estimate is reduced by 10% to make it more likely to fit:

```c
// scheduler.c:810-818
if (taskAgePeriods > TASK_AGE_EXPEDITE_COUNT) {
    taskRequiredTimeCycles *= TASK_AGE_EXPEDITE_SCALE;  // 0.9
}
```

---

## Execution Flow

### Main Scheduler Loop

```c
// scheduler.c:486-830 (pseudocode)
void scheduler(void) {
    while (true) {
        nowCycles = getCycleCounter();
        remainingCycles = nextTargetCycles - nowCycles;

        // === PHASE 1: Wait for gyro cycle ===
        if (gyroEnabled) {
            // Active polling until cycle boundary
            while (remainingCycles > 0) {
                nowCycles = getCycleCounter();
                remainingCycles = nextTargetCycles - nowCycles;
            }

            // === PHASE 2: Execute realtime tasks ===
            execute(TASK_GYRO);

            if (gyroFilterReady()) {
                execute(TASK_FILTER);
            }

            if (pidLoopReady()) {
                execute(TASK_PID);
            }

            // === PHASE 3: Synchronize to hardware ===
            // Every 50 cycles, correct timing skew
            if (++gyroCycleCount >= GYRO_LOCK_COUNT) {
                measureActualGyroRate();
                correctTimingSkew();
                gyroCycleCount = 0;
            }

            // Calculate time until next cycle
            nextTargetCycles += desiredPeriodCycles;
        }

        // === PHASE 4: Schedule non-realtime tasks ===
        remainingCycles = nextTargetCycles - getCycleCounter();

        if (remainingCycles > CHECK_GUARD_MARGIN) {
            selectedTask = NULL;
            highestPriority = 0;

            for (task in taskQueue) {
                if (task->priority == REALTIME) continue;

                dynamicPriority = calculateDynamicPriority(task);
                requiredTime = task->anticipatedTime + guardMargin;

                if (requiredTime < remainingCycles) {
                    if (dynamicPriority > highestPriority) {
                        selectedTask = task;
                        highestPriority = dynamicPriority;
                    }
                }
            }

            if (selectedTask) {
                execute(selectedTask);
                adjustGuardMargin(selectedTask);
            }
        }
    }
}
```

### Gyro Rate Synchronization

The scheduler tracks actual gyro hardware rate and corrects drift:

```c
// scheduler.c:624-695
// Measure actual gyro rate over 25,000 samples
if (gyroRateSampleCount >= GYRO_RATE_COUNT) {
    actualGyroRate = gyroRateSampleCount / elapsedTime;
    gyroRateSampleCount = 0;
}

// Every 50 cycles, remove accumulated skew
if (gyroCycleCount >= GYRO_LOCK_COUNT) {
    skew = actualNextCycle - expectedNextCycle;
    nextTargetCycles -= skew;  // Correct drift
}
```

---

## Deep Dive: Key Mechanisms

### Active Polling (Busy Wait)

```c
while (remainingCycles > 0) {
    nowCycles = getCycleCounter();
    remainingCycles = nextTargetCycles - nowCycles;
}
```

This is a **busy wait loop** that spins until the exact gyro cycle boundary.

#### Why Not Use Sleep or Interrupts?

| Approach | Problem |
|----------|---------|
| `sleep()` | OS-level, too coarse (milliseconds), not available on bare metal |
| Timer interrupt | Interrupt latency adds jitter (~1-5µs unpredictable delay) |
| **Busy wait** | Precise to ~1 cycle, deterministic, no latency |

#### Visual Timeline

```
Time ──────────────────────────────────────────────────────────►

     │◄─── Previous Gyro Cycle ───►│◄─── Current Gyro Cycle ───►│
     │                              │                             │
     │ [GYRO][FILTER][PID][tasks]   │ [GYRO][FILTER][PID][tasks]  │
     │                         ▲    │                             │
     │                         │    │                             │
     │                    ┌────┴────┐                             │
     │                    │ POLLING │                             │
     │                    │  LOOP   │                             │
     │                    └─────────┘                             │
                          "spin here until
                           nextTargetCycles"
```

#### Polling Threshold

```c
// scheduler.c:537-551
// Only start polling when we're close to the target
if (schedLoopRemainingCycles < schedLoopStartCycles) {
    while (schedLoopRemainingCycles > 0) {
        nowCycles = getCycleCounter();
        schedLoopRemainingCycles = cmpTimeCycles(nextTargetCycles, nowCycles);
    }
}
```

The `schedLoopStartCycles` threshold (1-12µs) prevents wasting too much time polling - it only starts when close to the target.

### Conditional Task Execution

```c
if (gyroFilterReady()) {
    execute(TASK_FILTER);
}

if (pidLoopReady()) {
    execute(TASK_PID);
}
```

#### Why Conditional?

This allows **FILTER and PID to run at a lower rate than GYRO** via `activePidLoopDenom`:

```
activePidLoopDenom = 1 (default):
  GYRO:   ████████████████████████  (every cycle)
  FILTER: ████████████████████████  (every cycle)
  PID:    ████████████████████████  (every cycle)

activePidLoopDenom = 2:
  GYRO:   ████████████████████████  (8kHz)
  FILTER: █   █   █   █   █   █     (4kHz, every 2nd cycle)
  PID:      █   █   █   █   █   █   (4kHz, offset by 1 cycle)

activePidLoopDenom = 4:
  GYRO:   ████████████████████████  (8kHz)
  FILTER: █       █       █         (2kHz, every 4th cycle)
  PID:        █       █       █     (2kHz, offset by 2 cycles)
```

#### The Counter Logic

```c
// core.c:1347-1372
static uint8_t pidUpdateCounter;

void taskGyroSample(timeUs_t currentTimeUs) {
    gyroUpdate();  // Always read gyro

    if (pidUpdateCounter % activePidLoopDenom == 0) {
        pidUpdateCounter = 0;
    }
    pidUpdateCounter++;
}

// FILTER runs when counter just reset (0, denom, 2*denom, ...)
bool gyroFilterReady(void) {
    return (pidUpdateCounter % activePidLoopDenom == 0);
}

// PID runs at half-phase offset (denom/2, denom+denom/2, ...)
bool pidLoopReady(void) {
    return ((pidUpdateCounter % activePidLoopDenom) == (activePidLoopDenom / 2));
}
```

#### Why Offset PID from FILTER?

Spreads the CPU load more evenly:

```
Without offset (both at same time):
  Cycle 0: [GYRO][FILTER][PID]████░░░░░░░░░░░  ← Heavy load
  Cycle 1: [GYRO]░░░░░░░░░░░░░░░░░░░░░░░░░░░░  ← Light load

With offset (PID delayed by half):
  Cycle 0: [GYRO][FILTER]██░░░░░░░░░░░░░░░░░░  ← Medium load
  Cycle 1: [GYRO][PID]████░░░░░░░░░░░░░░░░░░░  ← Medium load
```

### Timing Skew Correction

```c
if (++gyroCycleCount >= GYRO_LOCK_COUNT) {  // GYRO_LOCK_COUNT = 50
    measureActualGyroRate();
    correctTimingSkew();
    gyroCycleCount = 0;
}

nextTargetCycles += desiredPeriodCycles;
```

#### The Problem: Clock Drift

The scheduler calculates timing based on CPU clock, but the **gyro has its own crystal oscillator**. They drift apart:

```
CPU thinks:     |----125µs----|----125µs----|----125µs----|
Gyro actual:    |---124.8µs---|---124.8µs---|---124.8µs---|
                              ▲
                              │
                         After 50 cycles:
                         CPU is 10µs ahead of gyro!
```

#### The Solution: Periodic Correction

Every 50 gyro cycles (~6.25ms), the scheduler:

1. **Measures actual gyro rate** - tracks when gyro interrupts actually fire
2. **Calculates skew** - difference between expected and actual timing
3. **Corrects nextTargetCycles** - adjusts to re-sync with hardware

#### Skew Correction Code

```c
// scheduler.c:624-695 (simplified)

// Track actual gyro interrupt timing
static uint32_t gyroRateSampleCount;
static uint32_t gyroRateStartCycles;

void trackGyroRate() {
    gyroRateSampleCount++;

    // Every 25000 samples, calculate actual rate
    if (gyroRateSampleCount >= GYRO_RATE_COUNT) {
        uint32_t elapsed = getCycleCounter() - gyroRateStartCycles;
        actualGyroRate = gyroRateSampleCount / elapsed;
        gyroRateSampleCount = 0;
        gyroRateStartCycles = getCycleCounter();
    }
}

// Every 50 cycles, remove accumulated skew
if (gyroCycleCount >= GYRO_LOCK_COUNT) {
    int32_t skew = actualNextCycle - expectedNextCycle;
    nextTargetCycles -= skew;  // Nudge timing back into sync
    gyroCycleCount = 0;
}
```

#### Why 50 Cycles?

Trade-off between:
- **Too frequent** (every cycle): Overhead, jittery corrections
- **Too rare** (every 1000 cycles): Large accumulated skew before correction

50 cycles ≈ 6.25ms at 8kHz - small enough skew to correct smoothly.

### getCycleCounter() and DWT

The timing precision comes from the ARM Cortex-M **DWT (Data Watchpoint and Trace)** unit:

```c
// platform/common/stm32/system.c:157-160
uint32_t getCycleCounter(void)
{
    return DWT->CYCCNT;  // Hardware cycle counter register
}
```

#### DWT Cycle Counter Properties

| Property | Value |
|----------|-------|
| Resolution | 1 CPU clock cycle |
| At 168MHz (F4) | ~6ns per tick |
| At 480MHz (H7) | ~2ns per tick |
| Wrap-around | 32-bit (~8-25 seconds depending on clock) |

#### Initialization

```c
// system.c:57-90
void cycleCounterInit(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;  // Enable trace
    DWT->LAR = 0xC5ACCE55;  // Unlock DWT (magic value)
    DWT->CYCCNT = 0;        // Reset counter
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;  // Enable counting
}
```

#### Safe Comparison (Handles Wrap-Around)

```c
// time.h:50
static inline int32_t cmpTimeCycles(uint32_t a, uint32_t b) {
    return (int32_t)(a - b);
}
```

By casting to signed, wrap-around is handled correctly (e.g., `0x00000010 - 0xFFFFFFF0 = 32`).

---

## CPU Load Management

### System Load Tracking

```c
// scheduler.c:203-220
void taskSystemLoad(timeUs_t currentTimeUs) {
    static timeUs_t lastExecutedAtUs;
    timeDelta_t deltaTime = currentTimeUs - lastExecutedAtUs;

    // Load = (time spent in tasks) / (total time)
    averageSystemLoadPercent = 100 * taskTotalExecutionTime / deltaTime;

    taskTotalExecutionTime = 0;
    lastExecutedAtUs = currentTimeUs;
}
```

Runs at 10Hz via TASK_SYSTEM.

### Task Guard Margin

A buffer time before the next gyro cycle prevents overruns:

```c
// scheduler.c:374-379
taskGuardMinCycles = 3µs;   // Minimum margin
taskGuardMaxCycles = 6µs;   // Maximum margin
taskGuardCycles = 3µs;      // Current margin (adaptive)
```

### Adaptive Margin Adjustment

```c
// scheduler.c:800-806
cyclesOverdue = taskEndCycles - expectedEndCycles;

if (cyclesOverdue > 0) {
    // Task ran late, increase margin
    taskGuardCycles += 1µs;
} else if (spare_time > minimum_margin) {
    // Room to spare, slowly decrease margin
    taskGuardCycles -= 0.02µs;
}
```

The margin increases quickly (1µs per overrun) but decreases slowly (0.02µs per success), providing stability.

---

## Task Timing Estimation

### Execution Time Tracking

Each task maintains an estimated execution time:

```c
// scheduler.c:437-446
if (taskExecutionTimeUs > task->anticipatedExecutionTime) {
    // Actual exceeded estimate: snap to actual
    task->anticipatedExecutionTime = taskExecutionTimeUs;
} else {
    // Actual less than estimate: decay slowly
    // Uses exponential moving average with 1/128 weight
    task->anticipatedExecutionTime -=
        task->anticipatedExecutionTime >> TASK_EXEC_TIME_SHIFT;  // /128
}
```

This approach:
- Quickly adapts to slower execution (safety)
- Slowly reduces estimate when tasks run faster (efficiency)

### Statistics Tracked

```c
// Per task (scheduler.h:72-96)
typedef struct {
    uint32_t maxExecutionTimeUs;       // Peak execution time
    uint32_t totalExecutionTimeUs;     // Cumulative time
    uint32_t anticipatedExecutionTime; // Estimated next execution

    // 8-sample moving averages
    uint16_t movingAverageCycleTimeUs;
    uint16_t averageExecutionTime10thUs;
    uint16_t averageDeltaTime10thUs;
} taskInfo_t;
```

---

## Source File Reference

| File | Line | Content |
|------|------|---------|
| `scheduler/scheduler.c` | 486 | Main `scheduler()` loop |
| `scheduler/scheduler.c` | 406 | `schedulerExecuteTask()` |
| `scheduler/scheduler.c` | 364 | `schedulerInit()` |
| `scheduler/scheduler.c` | 139-199 | Task queue operations |
| `scheduler/scheduler.c` | 203-220 | `taskSystemLoad()` |
| `scheduler/scheduler.c` | 264-281 | `rescheduleTask()` |
| `scheduler/scheduler.c` | 800-806 | Guard margin adjustment |
| `scheduler/scheduler.h` | 62-70 | Priority enum |
| `scheduler/scheduler.h` | 72-96 | Task statistics structure |
| `fc/core.c` | 1347-1354 | `taskGyroSample()` |
| `fc/core.c` | 1357-1372 | `gyroFilterReady()`, `pidLoopReady()` |
| `fc/core.c` | 1374-1379 | `taskFiltering()` |
| `fc/core.c` | 1383-1404 | `taskMainPidLoop()` |
| `fc/tasks.c` | 355-481 | Task attribute definitions |
| `fc/tasks.c` | 496-674 | Task initialization |

---

## Design Rationale

### Why Cooperative Scheduling?

1. **No context switch overhead** - Tasks run to completion
2. **Predictable timing** - No preemption means deterministic execution
3. **Simple implementation** - No need for stack per task
4. **Low memory footprint** - Single stack shared by all tasks

### Why Gyro-Driven?

1. **Sensor determines timing** - Control loop synced to measurement
2. **Consistent loop rate** - Hardware timer more accurate than software
3. **Reduced jitter** - Active polling in final microseconds
4. **Phase alignment** - All realtime tasks execute in sequence

### Trade-offs

| Advantage | Disadvantage |
|-----------|--------------|
| Deterministic realtime | Tasks must be short |
| Low overhead | No preemption for urgent events |
| Simple debugging | Blocking task delays everything |
| Predictable memory | Manual time management |
