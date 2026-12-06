/**
 * @file    app_tasks.h
 * @brief   FreeRTOS application task declarations and task creation entry point.
 */

#ifndef APP_TASKS_H
#define APP_TASKS_H

#include "FreeRTOS.h"

/**
 * @brief Create all FreeRTOS application tasks with configured priorities and stacks.
 * @return pdPASS if all tasks were created successfully, pdFAIL otherwise.
 */
BaseType_t AppTasks_CreateAll(void);

void vInputTask(void *pvParameters);
void vSafetyTask(void *pvParameters);
void vGateControlTask(void *pvParameters);
void vLEDTask(void *pvParameters);

#endif /* APP_TASKS_H */
