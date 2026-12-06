/**
 * @file    board_config.h
 * @brief   Hardware pin definitions, timing parameters, and RTOS configuration
 *          for the Smart Parking Garage Gate System on Tiva-C TM4C123GH6PM.
 */

#ifndef BOARD_CONFIG_H
#define BOARD_CONFIG_H

#include <stdint.h>

/* ---------------------------------------------------------------------------
 * On-board Status LEDs (Port F)
 * ---------------------------------------------------------------------------*/
#define LED_OFF                    (0U)
#define LED_RED                    (1U << 1)   /* PF1: Gate closing            */
#define LED_GREEN                  (1U << 3)   /* PF3: Gate opening/reversing  */
#define LED_MASK                   (LED_RED | LED_GREEN)

/* ---------------------------------------------------------------------------
 * Control, Limit, and Safety Input Pins
 * ---------------------------------------------------------------------------*/
#define BTN_DRIVER_OPEN_PIN        (1U << 1)   /* PE1: Driver OPEN   (active-high) */
#define BTN_DRIVER_CLOSE_PIN       (1U << 0)   /* PB0: Driver CLOSE  (active-high) */
#define BTN_SECURITY_OPEN_PIN      (1U << 1)   /* PB1: Security OPEN (active-high) */
#define BTN_SECURITY_CLOSE_PIN     (1U << 0)   /* PD0: Security CLOSE(active-high) */
#define BTN_OPEN_LIMIT_PIN         (1U << 1)   /* PD1: Open limit    (active-high) */
#define BTN_CLOSED_LIMIT_PIN       (1U << 2)   /* PD2: Closed limit  (active-high) */
#define BTN_OBSTACLE_PIN           (1U << 4)   /* PF4: Obstacle/SW1  (active-low)  */

/* ---------------------------------------------------------------------------
 * GPIO Port Clock-Gating Constants
 * ---------------------------------------------------------------------------*/
#define RCGCGPIO_B                 (1U << 1)
#define RCGCGPIO_D                 (1U << 3)
#define RCGCGPIO_E                 (1U << 4)
#define RCGCGPIO_F                 (1U << 5)
#define RCGCGPIO_ALL               (RCGCGPIO_B | RCGCGPIO_D | RCGCGPIO_E | RCGCGPIO_F)

/* ---------------------------------------------------------------------------
 * Control & Timing Parameters
 * ---------------------------------------------------------------------------*/
#define SHORT_PRESS_MS             (700U)      /* < threshold: auto (one-touch) mode */
#define DEBOUNCE_SAMPLES           (3U)        /* Consecutive matching reads needed  */
#define REVERSE_TIME_MS            (500U)      /* Obstacle reverse duration (ms)     */

/* ---------------------------------------------------------------------------
 * FreeRTOS Task Periods, Priorities, Stack Sizes, and Queue Capacity
 * ---------------------------------------------------------------------------*/
#define BUTTON_QUEUE_LENGTH        (20U)

#define INPUT_TASK_PERIOD_MS       (10U)
#define SAFETY_TASK_PERIOD_MS      (10U)
#define GATE_CTRL_TASK_PERIOD_MS   (20U)
#define LED_TASK_PERIOD_MS         (20U)

#define TASK_PRIORITY_SAFETY       (5U)        /* Highest: obstacle & limit safety   */
#define TASK_PRIORITY_INPUT        (4U)        /* High: button sampling & debouncing */
#define TASK_PRIORITY_GATE_CTRL    (3U)        /* Medium: gate state machine         */
#define TASK_PRIORITY_LED          (2U)        /* Medium-Low: status LED updates     */

#define TASK_STACK_SAFETY          (128U)
#define TASK_STACK_INPUT           (128U)
#define TASK_STACK_GATE_CTRL       (256U)
#define TASK_STACK_LED             (128U)

#endif /* BOARD_CONFIG_H */
