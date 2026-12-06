/**
 * @file    app_tasks.c
 * @brief   FreeRTOS application tasks for input debouncing, safety monitoring,
 *          gate control state transitions, and LED status indication.
 */

#include "app_tasks.h"
#include "board_config.h"
#include "gpio_driver.h"
#include "gate_controller.h"
#include "task.h"

/* ---------------------------------------------------------------------------
 * TASK 1: Input Task (Priority 4 - High)
 *
 * Samples and debounces all 7 inputs every INPUT_TASK_PERIOD_MS.
 * Signals limit switch binary semaphores immediately on press for low-latency
 * handling by vSafetyTask, and queues all debounced press/release transitions.
 * ---------------------------------------------------------------------------*/
void vInputTask(void *pvParameters)
{
    uint32_t   raw[BTN_COUNT]        = {0};
    uint32_t   last_raw[BTN_COUNT]   = {0};
    uint32_t   stable[BTN_COUNT]     = {0};
    uint32_t   count[BTN_COUNT]      = {0};
    TickType_t press_tick[BTN_COUNT] = {0};

    (void)pvParameters;

    for (;;) {
        raw[BTN_DRIVER_OPEN]    = GPIO_ReadDriverOpen();
        raw[BTN_DRIVER_CLOSE]   = GPIO_ReadDriverClose();
        raw[BTN_SECURITY_OPEN]  = GPIO_ReadSecurityOpen();
        raw[BTN_SECURITY_CLOSE] = GPIO_ReadSecurityClose();
        raw[BTN_OPEN_LIMIT]     = GPIO_ReadOpenLimit();
        raw[BTN_CLOSED_LIMIT]   = GPIO_ReadClosedLimit();
        raw[BTN_OBSTACLE]       = GPIO_ReadObstacle();

        for (uint32_t i = 0U; i < (uint32_t)BTN_COUNT; i++) {
            if (raw[i] == last_raw[i]) {
                if (count[i] < DEBOUNCE_SAMPLES) {
                    count[i]++;
                }
            } else {
                count[i]    = 0U;
                last_raw[i] = raw[i];
            }

            if ((count[i] >= DEBOUNCE_SAMPLES) && (raw[i] != stable[i])) {
                QueueMessage msg;

                stable[i]   = raw[i];
                msg.btn     = (ButtonEvent)i;
                msg.pressed = stable[i];

                if (stable[i] != 0U) {
                    press_tick[i]         = xTaskGetTickCount();
                    msg.press_duration_ms = 0U;

                    /* Signal limit semaphores immediately on press */
                    if ((ButtonEvent)i == BTN_OPEN_LIMIT) {
                        GateController_SignalOpenLimit();
                    } else if ((ButtonEvent)i == BTN_CLOSED_LIMIT) {
                        GateController_SignalClosedLimit();
                    }
                } else {
                    TickType_t now = xTaskGetTickCount();
                    msg.press_duration_ms =
                        ((now - press_tick[i]) * 1000U) / (uint32_t)configTICK_RATE_HZ;
                }

                (void)GateController_SendButtonEvent(&msg);
            }
        }

        vTaskDelay(pdMS_TO_TICKS(INPUT_TASK_PERIOD_MS));
    }
}

/* ---------------------------------------------------------------------------
 * TASK 2: Safety Task (Priority 5 - Highest)
 *
 * Directly polls the obstacle sensor (bypassing the event queue) and checks
 * the limit-switch semaphores and reversal timer for deterministic safety.
 * ---------------------------------------------------------------------------*/
void vSafetyTask(void *pvParameters)
{
    (void)pvParameters;

    for (;;) {
        if (GPIO_ReadObstacle() != 0U) {
            GateController_HandleObstacleDetected();

            /* Wait until obstacle clears before sampling again */
            while (GPIO_ReadObstacle() != 0U) {
                vTaskDelay(pdMS_TO_TICKS(SAFETY_TASK_PERIOD_MS));
            }
        }

        GateController_UpdateReverseTimeout();
        GateController_ProcessLimitSwitches();

        vTaskDelay(pdMS_TO_TICKS(SAFETY_TASK_PERIOD_MS));
    }
}

/* ---------------------------------------------------------------------------
 * TASK 3: Gate Control Task (Priority 3 - Medium)
 *
 * Drains queued button events and drives the gate state machine.
 * ---------------------------------------------------------------------------*/
void vGateControlTask(void *pvParameters)
{
    QueueMessage msg;

    (void)pvParameters;

    for (;;) {
        while (GateController_ReceiveButtonEvent(&msg) == pdTRUE) {
            GateController_ProcessButtonEvent(&msg);
        }

        vTaskDelay(pdMS_TO_TICKS(GATE_CTRL_TASK_PERIOD_MS));
    }
}

/* ---------------------------------------------------------------------------
 * TASK 4: LED Control Task (Priority 2 - Medium-Low)
 *
 * Reflects the current gate state on the Tiva-C on-board status LEDs.
 * ---------------------------------------------------------------------------*/
void vLEDTask(void *pvParameters)
{
    (void)pvParameters;

    for (;;) {
        GateState current_state = GateController_GetState();

        switch (current_state) {
            case OPENING:
            case REVERSING:
                GPIO_LEDSet(LED_GREEN);
                break;

            case CLOSING:
                GPIO_LEDSet(LED_RED);
                break;

            case IDLE_OPEN:
            case IDLE_CLOSED:
            case STOPPED_MIDWAY:
            default:
                GPIO_LEDSet(LED_OFF);
                break;
        }

        vTaskDelay(pdMS_TO_TICKS(LED_TASK_PERIOD_MS));
    }
}

/* ---------------------------------------------------------------------------
 * Task Creation
 * ---------------------------------------------------------------------------*/
BaseType_t AppTasks_CreateAll(void)
{
    if (xTaskCreate(vInputTask, "Input", TASK_STACK_INPUT, NULL,
                    TASK_PRIORITY_INPUT, NULL) != pdPASS) {
        return pdFAIL;
    }

    if (xTaskCreate(vSafetyTask, "Safety", TASK_STACK_SAFETY, NULL,
                    TASK_PRIORITY_SAFETY, NULL) != pdPASS) {
        return pdFAIL;
    }

    if (xTaskCreate(vGateControlTask, "Gate", TASK_STACK_GATE_CTRL, NULL,
                    TASK_PRIORITY_GATE_CTRL, NULL) != pdPASS) {
        return pdFAIL;
    }

    if (xTaskCreate(vLEDTask, "LED", TASK_STACK_LED, NULL,
                    TASK_PRIORITY_LED, NULL) != pdPASS) {
        return pdFAIL;
    }

    return pdPASS;
}
