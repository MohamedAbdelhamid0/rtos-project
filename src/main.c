/**
 * @file    main.c
 * @brief   Entry point for the Smart Parking Garage Gate System (FreeRTOS).
 * @target  Texas Instruments Tiva-C LaunchPad (TM4C123GH6PM)
 */

#include "board_config.h"
#include "gpio_driver.h"
#include "gate_controller.h"
#include "app_tasks.h"
#include "FreeRTOS.h"
#include "task.h"

int main(void)
{
    GPIO_Init();
    GPIO_LEDSet(LED_OFF);

    if (GateController_Init() != pdPASS) {
        for (;;) {
            /* RTOS synchronization object allocation failed */
        }
    }

    if (AppTasks_CreateAll() != pdPASS) {
        for (;;) {
            /* FreeRTOS task creation failed */
        }
    }

    vTaskStartScheduler();

    for (;;) {
        /* Should never reach here unless scheduler fails to start */
    }
}
