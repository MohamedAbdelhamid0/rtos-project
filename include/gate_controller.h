/**
 * @file    gate_controller.h
 * @brief   Thread-safe gate state machine, RTOS synchronization primitives,
 *          and multi-panel conflict/priority resolution API.
 */

#ifndef GATE_CONTROLLER_H
#define GATE_CONTROLLER_H

#include <stdint.h>
#include "FreeRTOS.h"

/**
 * @brief Operational states of the parking garage gate.
 */
typedef enum {
    IDLE_CLOSED = 0,
    OPENING,
    IDLE_OPEN,
    CLOSING,
    STOPPED_MIDWAY,
    REVERSING
} GateState;

/**
 * @brief Logical identifiers for all debounced hardware inputs.
 */
typedef enum {
    BTN_DRIVER_OPEN = 0,
    BTN_DRIVER_CLOSE,
    BTN_SECURITY_OPEN,
    BTN_SECURITY_CLOSE,
    BTN_OPEN_LIMIT,
    BTN_CLOSED_LIMIT,
    BTN_OBSTACLE,
    BTN_COUNT
} ButtonEvent;

/**
 * @brief Debounced button event passed from the Input Task to the Gate Control Task.
 */
typedef struct {
    ButtonEvent btn;
    uint32_t    pressed;            /* 1 = press, 0 = release       */
    uint32_t    press_duration_ms;  /* Valid only on release events */
} QueueMessage;

/**
 * @brief Allocate RTOS queue, mutex, and limit semaphores and reset gate state.
 * @return pdPASS on success, pdFAIL if any RTOS object could not be created.
 */
BaseType_t GateController_Init(void);

/**
 * @brief Enqueue a debounced button event without blocking.
 */
BaseType_t GateController_SendButtonEvent(const QueueMessage *msg);

/**
 * @brief Dequeue the next pending button event without blocking.
 */
BaseType_t GateController_ReceiveButtonEvent(QueueMessage *msg);

/**
 * @brief Signal the open-limit binary semaphore for immediate safety handling.
 */
void GateController_SignalOpenLimit(void);

/**
 * @brief Signal the closed-limit binary semaphore for immediate safety handling.
 */
void GateController_SignalClosedLimit(void);

/**
 * @brief Trigger an immediate safety reversal if an obstacle is detected while closing.
 */
void GateController_HandleObstacleDetected(void);

/**
 * @brief Transition from REVERSING to STOPPED_MIDWAY once REVERSE_TIME_MS elapses.
 */
void GateController_UpdateReverseTimeout(void);

/**
 * @brief Process pending open/closed limit switch semaphores.
 */
void GateController_ProcessLimitSwitches(void);

/**
 * @brief Update gate state and resolve panel priorities for a control button event.
 */
void GateController_ProcessButtonEvent(const QueueMessage *msg);

/**
 * @brief Read the current gate state in a mutex-protected manner.
 */
GateState GateController_GetState(void);

#endif /* GATE_CONTROLLER_H */
