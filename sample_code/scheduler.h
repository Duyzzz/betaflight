/*
 * Cooperative Task Scheduler for flight controller
 * Simplified version based on Betaflight's src/main/scheduler/scheduler.c
 *
 * Key concepts:
 * - Non-preemptive (cooperative): tasks run to completion
 * - Priority-based with dynamic aging to prevent starvation
 * - Time-budget aware: only runs tasks if time permits before deadline
 * - Supports both time-driven and event-driven tasks
 *
 * Real-time task (e.g., gyro/PID) runs at fixed rate
 * Other tasks fill remaining time in priority order
 */

#pragma once

#include <stdint.h>
#include <stdbool.h>

// Time types (microseconds)
typedef uint32_t timeUs_t;
typedef int32_t timeDelta_t;

// Convert period specifications
#define TASK_PERIOD_HZ(hz)  (1000000 / (hz))
#define TASK_PERIOD_MS(ms)  ((ms) * 1000)
#define TASK_PERIOD_US(us)  (us)

// Maximum number of tasks
#define SCHEDULER_MAX_TASKS 16

// Moving average sample count for statistics
#define TASK_STATS_MOVING_SUM_COUNT 8

/*
 * Task priority levels
 *
 * REALTIME: Runs at fixed rate, outside normal scheduling (gyro/PID)
 * Others: Compete for remaining time based on priority + age
 */
typedef enum {
    TASK_PRIORITY_REALTIME = -1,  // Fixed-rate, highest priority
    TASK_PRIORITY_LOWEST = 1,
    TASK_PRIORITY_LOW = 2,
    TASK_PRIORITY_MEDIUM = 3,
    TASK_PRIORITY_MEDIUM_HIGH = 4,
    TASK_PRIORITY_HIGH = 5,
} taskPriority_e;

/*
 * Task function signature
 * @param currentTimeUs  Current time in microseconds
 */
typedef void (*taskFunc_t)(timeUs_t currentTimeUs);

/*
 * Check function signature (for event-driven tasks)
 * @param currentTimeUs  Current time
 * @param deltaTimeUs    Time since last execution
 * @return               True if task is ready to run
 */
typedef bool (*taskCheckFunc_t)(timeUs_t currentTimeUs, timeDelta_t deltaTimeUs);

/*
 * Task configuration (static, set at compile time)
 */
typedef struct {
    const char *taskName;           // Human-readable name for debugging
    taskFunc_t taskFunc;            // Function to execute
    taskCheckFunc_t checkFunc;      // Optional: event-driven check (NULL = time-driven)
    timeDelta_t desiredPeriodUs;    // Target period between executions
    int8_t staticPriority;          // Base priority level
} taskConfig_t;

/*
 * Task runtime state (dynamic, updated during execution)
 */
typedef struct {
    // Configuration reference
    const taskConfig_t *config;

    // Scheduling state
    bool enabled;                   // Task is active
    uint16_t dynamicPriority;       // Current priority (increases with age)
    uint16_t taskAgePeriods;        // How many periods overdue
    timeUs_t lastExecutedAtUs;      // Last execution time
    timeUs_t lastSignaledAtUs;      // Last time check function returned true

    // Execution time tracking
    timeUs_t anticipatedExecutionTimeUs;  // Expected duration
    timeUs_t maxExecutionTimeUs;          // Worst case observed
    timeUs_t totalExecutionTimeUs;        // Cumulative execution time
    uint32_t movingSumExecutionTimeUs;    // For moving average
    uint32_t movingSumDeltaTimeUs;        // Period moving average

    // Statistics
    uint32_t executionCount;        // Total executions
    uint32_t lateCount;             // Times task ran late
} task_t;

/*
 * Task information for debugging/monitoring
 */
typedef struct {
    const char *taskName;
    bool isEnabled;
    int8_t staticPriority;
    timeDelta_t desiredPeriodUs;
    timeUs_t averageExecutionTimeUs;
    timeUs_t maxExecutionTimeUs;
    timeUs_t averageDeltaTimeUs;
    uint32_t executionCount;
    uint32_t lateCount;
} taskInfo_t;

/*
 * Scheduler statistics
 */
typedef struct {
    uint16_t averageLoadPercent;    // CPU utilization
    timeUs_t totalIdleTimeUs;       // Time spent idle
    uint32_t cycleCount;            // Total scheduler cycles
} schedulerStats_t;

// Task ID type (index into task array)
typedef int8_t taskId_t;

#define TASK_ID_NONE (-1)

/*
 * Initialize the scheduler
 *
 * @param realtimePeriodUs  Period of realtime task in microseconds (e.g., 125 for 8kHz)
 */
void schedulerInit(timeDelta_t realtimePeriodUs);

/*
 * Register a task with the scheduler
 *
 * @param config    Task configuration (must persist, typically static const)
 * @return          Task ID, or TASK_ID_NONE on failure
 */
taskId_t schedulerRegisterTask(const taskConfig_t *config);

/*
 * Enable or disable a task
 *
 * @param taskId    Task ID from registration
 * @param enabled   True to enable, false to disable
 */
void schedulerSetTaskEnabled(taskId_t taskId, bool enabled);

/*
 * Change task period
 *
 * @param taskId        Task ID
 * @param newPeriodUs   New period in microseconds
 */
void schedulerSetTaskPeriod(taskId_t taskId, timeDelta_t newPeriodUs);

/*
 * Get task information for monitoring
 *
 * @param taskId    Task ID
 * @param info      Output structure for task info
 * @return          True if task exists
 */
bool schedulerGetTaskInfo(taskId_t taskId, taskInfo_t *info);

/*
 * Get scheduler statistics
 *
 * @param stats     Output structure for stats
 */
void schedulerGetStats(schedulerStats_t *stats);

/*
 * Reset task statistics
 *
 * @param taskId    Task ID, or TASK_ID_NONE to reset all
 */
void schedulerResetStats(taskId_t taskId);

/*
 * Run one scheduler cycle
 *
 * This is the main scheduler function. Call it in a loop.
 * It handles:
 * - Running the realtime task at its fixed rate
 * - Selecting and running one non-realtime task if time permits
 *
 * @param currentTimeUs  Current time in microseconds
 */
void schedulerRun(timeUs_t currentTimeUs);

/*
 * Get current time in microseconds
 * Platform-specific implementation required
 */
timeUs_t microsISR(void);
