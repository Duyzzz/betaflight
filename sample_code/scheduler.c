/*
 * Cooperative Task Scheduler for flight controller
 * Simplified version based on Betaflight's src/main/scheduler/scheduler.c
 *
 * Scheduling Algorithm:
 * =====================
 *
 * The scheduler uses a priority-based cooperative (non-preemptive) approach:
 *
 * 1. REALTIME TASK (e.g., gyro/PID loop)
 *    - Runs at fixed rate (e.g., 8kHz)
 *    - Highest priority, always runs when due
 *    - Other tasks must fit in remaining time
 *
 * 2. NON-REALTIME TASKS
 *    - Selected based on dynamic priority
 *    - Dynamic priority = staticPriority * agePeriods
 *    - Age increases when task is overdue (prevents starvation)
 *    - Only runs if estimated execution time fits before next deadline
 *
 * 3. TIME BUDGET
 *    - Each cycle has deadline = last realtime execution + period
 *    - Non-realtime task selected only if:
 *      anticipatedExecutionTime < timeUntilDeadline - guardMargin
 *
 * 4. EVENT-DRIVEN TASKS
 *    - Have checkFunc that returns true when ready
 *    - Only considered for scheduling when check returns true
 *    - Useful for tasks waiting on external events (RX data, etc.)
 */

#include <string.h>
#include <stdio.h>

#include "platform.h"
#include "scheduler.h"

// Guard margin to leave before deadline (microseconds)
#define TASK_GUARD_MARGIN_US 5

// Minimum task period to prevent scheduler overload
#define SCHEDULER_DELAY_LIMIT_US 10

// Task queue (sorted by static priority during registration)
static task_t tasks[SCHEDULER_MAX_TASKS];
static int8_t taskCount = 0;

// Realtime task (if registered)
static taskId_t realtimeTaskId = TASK_ID_NONE;
static timeDelta_t realtimePeriodUs = 0;
static timeUs_t nextRealtimeTimeUs = 0;

// Statistics
static timeUs_t lastCycleTimeUs = 0;
static timeUs_t totalExecutionTimeUs = 0;
static uint16_t averageLoadPercent = 0;
static uint32_t cycleCount = 0;

void schedulerInit(timeDelta_t periodUs)
{
    memset(tasks, 0, sizeof(tasks));
    taskCount = 0;
    realtimeTaskId = TASK_ID_NONE;
    realtimePeriodUs = periodUs;
    nextRealtimeTimeUs = 0;
    lastCycleTimeUs = 0;
    totalExecutionTimeUs = 0;
    averageLoadPercent = 0;
    cycleCount = 0;
}

taskId_t schedulerRegisterTask(const taskConfig_t *config)
{
    if (!config || !config->taskFunc || taskCount >= SCHEDULER_MAX_TASKS) {
        return TASK_ID_NONE;
    }

    // Simply append task (don't sort - simpler and IDs stay stable)
    taskId_t taskId = taskCount;
    task_t *task = &tasks[taskId];
    memset(task, 0, sizeof(*task));
    task->config = config;
    task->enabled = false;
    task->anticipatedExecutionTimeUs = 10;  // Initial estimate

    taskCount++;

    // Track realtime task
    if (config->staticPriority == TASK_PRIORITY_REALTIME) {
        realtimeTaskId = taskId;
    }

    return taskId;
}

void schedulerSetTaskEnabled(taskId_t taskId, bool enabled)
{
    if (taskId >= 0 && taskId < taskCount) {
        tasks[taskId].enabled = enabled;
        if (enabled) {
            tasks[taskId].lastExecutedAtUs = 0;
            tasks[taskId].dynamicPriority = 0;
            tasks[taskId].taskAgePeriods = 0;
        }
    }
}

void schedulerSetTaskPeriod(taskId_t taskId, timeDelta_t newPeriodUs)
{
    if (taskId >= 0 && taskId < taskCount) {
        // Note: This modifies the config, which should ideally be const
        // In real implementation, desiredPeriodUs would be in task_t
        taskConfig_t *config = (taskConfig_t *)tasks[taskId].config;
        config->desiredPeriodUs = (newPeriodUs > SCHEDULER_DELAY_LIMIT_US) ?
                                   newPeriodUs : SCHEDULER_DELAY_LIMIT_US;
    }
}

bool schedulerGetTaskInfo(taskId_t taskId, taskInfo_t *info)
{
    if (taskId < 0 || taskId >= taskCount || !info) {
        return false;
    }

    const task_t *task = &tasks[taskId];

    info->taskName = task->config->taskName;
    info->isEnabled = task->enabled;
    info->staticPriority = task->config->staticPriority;
    info->desiredPeriodUs = task->config->desiredPeriodUs;
    info->maxExecutionTimeUs = task->maxExecutionTimeUs;
    info->averageExecutionTimeUs = task->movingSumExecutionTimeUs / TASK_STATS_MOVING_SUM_COUNT;
    info->averageDeltaTimeUs = task->movingSumDeltaTimeUs / TASK_STATS_MOVING_SUM_COUNT;
    info->executionCount = task->executionCount;
    info->lateCount = task->lateCount;

    return true;
}

void schedulerGetStats(schedulerStats_t *stats)
{
    if (stats) {
        stats->averageLoadPercent = averageLoadPercent;
        stats->cycleCount = cycleCount;
        stats->totalIdleTimeUs = 0;  // Would need tracking
    }
}

void schedulerResetStats(taskId_t taskId)
{
    if (taskId == TASK_ID_NONE) {
        // Reset all
        for (int8_t i = 0; i < taskCount; i++) {
            tasks[i].maxExecutionTimeUs = 0;
            tasks[i].totalExecutionTimeUs = 0;
            tasks[i].movingSumExecutionTimeUs = 0;
            tasks[i].movingSumDeltaTimeUs = 0;
            tasks[i].executionCount = 0;
            tasks[i].lateCount = 0;
        }
    } else if (taskId >= 0 && taskId < taskCount) {
        task_t *task = &tasks[taskId];
        task->maxExecutionTimeUs = 0;
        task->totalExecutionTimeUs = 0;
        task->movingSumExecutionTimeUs = 0;
        task->movingSumDeltaTimeUs = 0;
        task->executionCount = 0;
        task->lateCount = 0;
    }
}

/*
 * Execute a task and update statistics
 */
static void executeTask(task_t *task, timeUs_t currentTimeUs)
{
    // Record timing
    timeDelta_t deltaTimeUs = currentTimeUs - task->lastExecutedAtUs;

    // Execute task
    timeUs_t startTimeUs = microsISR();
    task->config->taskFunc(currentTimeUs);
    timeUs_t executionTimeUs = microsISR() - startTimeUs;

    // Update state
    task->lastExecutedAtUs = currentTimeUs;
    task->dynamicPriority = 0;
    task->taskAgePeriods = 0;
    task->executionCount++;

    // Update execution time tracking
    task->totalExecutionTimeUs += executionTimeUs;
    totalExecutionTimeUs += executionTimeUs;

    // Moving average of execution time (for scheduling estimates)
    task->movingSumExecutionTimeUs += executionTimeUs -
        (task->movingSumExecutionTimeUs / TASK_STATS_MOVING_SUM_COUNT);

    // Moving average of period
    if (task->lastExecutedAtUs > 0) {
        task->movingSumDeltaTimeUs += deltaTimeUs -
            (task->movingSumDeltaTimeUs / TASK_STATS_MOVING_SUM_COUNT);
    }

    // Track max execution time
    if (executionTimeUs > task->maxExecutionTimeUs) {
        task->maxExecutionTimeUs = executionTimeUs;
    }

    // Update anticipated execution time (slowly decay toward actual)
    if (executionTimeUs > task->anticipatedExecutionTimeUs) {
        task->anticipatedExecutionTimeUs = executionTimeUs;
    } else if (task->anticipatedExecutionTimeUs > 1) {
        task->anticipatedExecutionTimeUs--;
    }
}

/*
 * Select the highest priority ready task that fits in the time budget
 */
static task_t* selectTask(timeUs_t currentTimeUs, timeDelta_t availableTimeUs)
{
    task_t *selectedTask = NULL;
    uint16_t selectedPriority = 0;

    for (int8_t i = 0; i < taskCount; i++) {
        task_t *task = &tasks[i];

        // Skip disabled tasks and realtime task
        if (!task->enabled || task->config->staticPriority == TASK_PRIORITY_REALTIME) {
            continue;
        }

        // Calculate age in periods
        timeDelta_t timeSinceExec = currentTimeUs - task->lastExecutedAtUs;
        task->taskAgePeriods = timeSinceExec / task->config->desiredPeriodUs;

        // Check if task is ready
        bool isReady = false;

        if (task->config->checkFunc) {
            // Event-driven task: check function decides
            if (task->dynamicPriority > 0) {
                // Already signaled, check age
                task->taskAgePeriods = 1 + (currentTimeUs - task->lastSignaledAtUs) /
                                           task->config->desiredPeriodUs;
                isReady = true;
            } else if (task->config->checkFunc(currentTimeUs, timeSinceExec)) {
                // Just became ready
                task->lastSignaledAtUs = currentTimeUs;
                task->taskAgePeriods = 1;
                isReady = true;
            }
        } else {
            // Time-driven task: ready if period elapsed
            isReady = (task->taskAgePeriods > 0);
        }

        if (!isReady) {
            task->dynamicPriority = 0;
            continue;
        }

        // Calculate dynamic priority (increases with age to prevent starvation)
        task->dynamicPriority = 1 + task->config->staticPriority * task->taskAgePeriods;

        // Check if this task has higher priority than current selection
        if (task->dynamicPriority > selectedPriority) {
            // Check if task fits in time budget
            timeDelta_t requiredTimeUs = task->anticipatedExecutionTimeUs + TASK_GUARD_MARGIN_US;

            if (requiredTimeUs <= availableTimeUs) {
                selectedPriority = task->dynamicPriority;
                selectedTask = task;
            } else {
                // Task too long, but mark it late if very overdue
                if (task->taskAgePeriods > 5) {
                    task->lateCount++;
                }
            }
        }
    }

    return selectedTask;
}

void schedulerRun(timeUs_t currentTimeUs)
{
    cycleCount++;

    // Update load calculation periodically
    if (lastCycleTimeUs > 0) {
        timeDelta_t deltaTimeUs = currentTimeUs - lastCycleTimeUs;
        if (deltaTimeUs > 0) {
            // Calculate load as % of time spent executing tasks
            uint16_t load = (100 * totalExecutionTimeUs) / deltaTimeUs;
            averageLoadPercent = (averageLoadPercent * 7 + load) / 8;  // Smooth
            totalExecutionTimeUs = 0;
        }
    }
    lastCycleTimeUs = currentTimeUs;

    // Initialize realtime deadline on first run
    if (nextRealtimeTimeUs == 0) {
        nextRealtimeTimeUs = currentTimeUs + realtimePeriodUs;
    }

    // Check if realtime task is due
    if (realtimeTaskId != TASK_ID_NONE && tasks[realtimeTaskId].enabled) {
        task_t *realtimeTask = &tasks[realtimeTaskId];

        // Wait for realtime deadline (busy wait in real implementation)
        if ((timeDelta_t)(currentTimeUs - nextRealtimeTimeUs) >= 0) {
            // Execute realtime task
            executeTask(realtimeTask, currentTimeUs);

            // Set next deadline
            nextRealtimeTimeUs += realtimePeriodUs;

            // Handle overrun (skip cycles if grossly behind)
            if ((timeDelta_t)(currentTimeUs - nextRealtimeTimeUs) > (timeDelta_t)realtimePeriodUs) {
                nextRealtimeTimeUs = currentTimeUs + realtimePeriodUs;
            }
        }
    }

    // Calculate time until next realtime deadline
    timeDelta_t availableTimeUs = nextRealtimeTimeUs - microsISR() - TASK_GUARD_MARGIN_US;

    // If time available, try to run a non-realtime task
    if (availableTimeUs > TASK_GUARD_MARGIN_US) {
        task_t *selectedTask = selectTask(currentTimeUs, availableTimeUs);

        if (selectedTask) {
            executeTask(selectedTask, currentTimeUs);
        }
    }
}

/*
 * Print scheduler status (for debugging)
 */
void schedulerPrintStatus(void)
{
    printf("\nScheduler Status:\n");
    printf("  Tasks: %d, Load: %d%%, Cycles: %u\n",
           taskCount, averageLoadPercent, cycleCount);
    printf("\n  ID | Pri | Period(us) |  Avg(us) |  Max(us) |  Runs  | Late | Name\n");
    printf("  ---|-----|------------|----------|----------|--------|------|------\n");

    for (int8_t i = 0; i < taskCount; i++) {
        taskInfo_t info;
        if (schedulerGetTaskInfo(i, &info)) {
            printf("  %2d | %3d | %10d | %8u | %8u | %6u | %4u | %s%s\n",
                   i,
                   info.staticPriority,
                   info.desiredPeriodUs,
                   (unsigned)info.averageExecutionTimeUs,
                   (unsigned)info.maxExecutionTimeUs,
                   info.executionCount,
                   (unsigned)info.lateCount,
                   info.taskName,
                   info.isEnabled ? "" : " (disabled)");
        }
    }
}
