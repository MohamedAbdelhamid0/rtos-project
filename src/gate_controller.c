/**
 * @file    gate_controller.c
 * @brief   Mutex-protected gate state machine, RTOS IPC primitives, and
 *          multi-panel priority/conflict resolution.
 */

#include "gate_controller.h"
#include "board_config.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"

/* ---------------------------------------------------------------------------
 * RTOS Synchronization Handles
 * ---------------------------------------------------------------------------*/
static QueueHandle_t     button_queue    = NULL;
static SemaphoreHandle_t gate_mutex      = NULL;
static SemaphoreHandle_t open_limit_sem  = NULL;
static SemaphoreHandle_t close_limit_sem = NULL;

/* ---------------------------------------------------------------------------
 * Shared Gate State (all accesses guarded by gate_mutex)
 * ---------------------------------------------------------------------------*/
static volatile GateState  gate_state          = IDLE_CLOSED;
static volatile uint32_t   driver_open_held    = 0U;
static volatile uint32_t   driver_close_held   = 0U;
static volatile uint32_t   security_open_held  = 0U;
static volatile uint32_t   security_close_held = 0U;
static volatile TickType_t reverse_start_tick  = 0U;

/* ---------------------------------------------------------------------------
 * Internal Helpers (caller must hold gate_mutex)
 * ---------------------------------------------------------------------------*/

/**
 * @brief Resolve simultaneous button conflicts across driver and security panels.
 *
 * Rules:
 *  1. Same-panel open + close held simultaneously -> immediate safe stop.
 *  2. Cross-panel conflict -> security panel overrides driver panel.
 */
static void ApplyPriorityAndConflicts(void)
{
    /* Same-panel conflict -> safe stop */
    if ((driver_open_held != 0U) && (driver_close_held != 0U)) {
        gate_state = STOPPED_MIDWAY;
        return;
    }
    if ((security_open_held != 0U) && (security_close_held != 0U)) {
        gate_state = STOPPED_MIDWAY;
        return;
    }

    /* Cross-panel conflict -> security panel overrides driver panel */
    if ((security_open_held != 0U) && (driver_close_held != 0U)) {
        gate_state = OPENING;
        return;
    }
    if ((security_close_held != 0U) && (driver_open_held != 0U)) {
        gate_state = CLOSING;
        return;
    }
}

/**
 * @brief Process a press or release event for an open/close control button.
 *
 * - Press: begin motion in target_state.
 * - Release after long hold (>= SHORT_PRESS_MS): manual mode -> stop midway.
 * - Release after short tap (< SHORT_PRESS_MS): auto mode -> keep moving.
 */
static void HandleMotionButton(volatile uint32_t *held_flag,
                               GateState target_state,
                               const QueueMessage *msg)
{
    *held_flag = msg->pressed;

    if (msg->pressed != 0U) {
        gate_state = target_state;
    } else if (msg->press_duration_ms >= SHORT_PRESS_MS) {
        if (gate_state == target_state) {
            gate_state = STOPPED_MIDWAY;
        }
    }
}

/* ---------------------------------------------------------------------------
 * Public API
 * ---------------------------------------------------------------------------*/

BaseType_t GateController_Init(void)
{
    gate_state          = IDLE_CLOSED;
    driver_open_held    = 0U;
    driver_close_held   = 0U;
    security_open_held  = 0U;
    security_close_held = 0U;
    reverse_start_tick  = 0U;

    button_queue    = xQueueCreate(BUTTON_QUEUE_LENGTH, sizeof(QueueMessage));
    gate_mutex      = xSemaphoreCreateMutex();
    open_limit_sem  = xSemaphoreCreateBinary();
    close_limit_sem = xSemaphoreCreateBinary();

    if ((button_queue    == NULL) ||
        (gate_mutex      == NULL) ||
        (open_limit_sem  == NULL) ||
        (close_limit_sem == NULL)) {
        return pdFAIL;
    }

    return pdPASS;
}

BaseType_t GateController_SendButtonEvent(const QueueMessage *msg)
{
    return xQueueSend(button_queue, msg, 0U);
}

BaseType_t GateController_ReceiveButtonEvent(QueueMessage *msg)
{
    return xQueueReceive(button_queue, msg, 0U);
}

void GateController_SignalOpenLimit(void)
{
    (void)xSemaphoreGive(open_limit_sem);
}

void GateController_SignalClosedLimit(void)
{
    (void)xSemaphoreGive(close_limit_sem);
}

void GateController_HandleObstacleDetected(void)
{
    (void)xSemaphoreTake(gate_mutex, portMAX_DELAY);

    if (gate_state == CLOSING) {
        /* Clear held close flags so the priority resolver cannot re-assert
         * CLOSING while the gate is executing its safety reversal. */
        driver_close_held   = 0U;
        security_close_held = 0U;

        gate_state         = REVERSING;
        reverse_start_tick = xTaskGetTickCount();
    }

    (void)xSemaphoreGive(gate_mutex);
}

void GateController_UpdateReverseTimeout(void)
{
    (void)xSemaphoreTake(gate_mutex, portMAX_DELAY);

    if (gate_state == REVERSING) {
        if ((xTaskGetTickCount() - reverse_start_tick) >= pdMS_TO_TICKS(REVERSE_TIME_MS)) {
            gate_state = STOPPED_MIDWAY;
        }
    }

    (void)xSemaphoreGive(gate_mutex);
}

void GateController_ProcessLimitSwitches(void)
{
    if (xSemaphoreTake(open_limit_sem, 0U) == pdTRUE) {
        (void)xSemaphoreTake(gate_mutex, portMAX_DELAY);
        if ((gate_state == OPENING) || (gate_state == REVERSING)) {
            gate_state = IDLE_OPEN;
        }
        (void)xSemaphoreGive(gate_mutex);
    }

    if (xSemaphoreTake(close_limit_sem, 0U) == pdTRUE) {
        (void)xSemaphoreTake(gate_mutex, portMAX_DELAY);
        if (gate_state == CLOSING) {
            gate_state = IDLE_CLOSED;
        }
        (void)xSemaphoreGive(gate_mutex);
    }
}

void GateController_ProcessButtonEvent(const QueueMessage *msg)
{
    uint8_t resolve_priority = 0U;

    (void)xSemaphoreTake(gate_mutex, portMAX_DELAY);

    switch (msg->btn) {
        case BTN_DRIVER_OPEN:
            HandleMotionButton(&driver_open_held, OPENING, msg);
            resolve_priority = 1U;
            break;

        case BTN_DRIVER_CLOSE:
            HandleMotionButton(&driver_close_held, CLOSING, msg);
            resolve_priority = 1U;
            break;

        case BTN_SECURITY_OPEN:
            HandleMotionButton(&security_open_held, OPENING, msg);
            resolve_priority = 1U;
            break;

        case BTN_SECURITY_CLOSE:
            HandleMotionButton(&security_close_held, CLOSING, msg);
            resolve_priority = 1U;
            break;

        case BTN_OPEN_LIMIT:
        case BTN_CLOSED_LIMIT:
        case BTN_OBSTACLE:
        default:
            /* Limit switches and obstacle events are owned by vSafetyTask */
            break;
    }

    if (resolve_priority != 0U) {
        ApplyPriorityAndConflicts();
    }

    (void)xSemaphoreGive(gate_mutex);
}

GateState GateController_GetState(void)
{
    GateState state;

    (void)xSemaphoreTake(gate_mutex, portMAX_DELAY);
    state = gate_state;
    (void)xSemaphoreGive(gate_mutex);

    return state;
}
