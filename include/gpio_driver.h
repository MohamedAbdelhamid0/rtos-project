/**
 * @file    gpio_driver.h
 * @brief   Hardware abstraction layer for Tiva-C TM4C123GH6PM GPIO inputs and LEDs.
 */

#ifndef GPIO_DRIVER_H
#define GPIO_DRIVER_H

#include <stdint.h>

/**
 * @brief Configure all GPIO ports used for control buttons, limit switches,
 *        obstacle detection, and status LEDs.
 */
void GPIO_Init(void);

/**
 * @brief Set the on-board status LEDs using LED_* bitmasks from board_config.h.
 * @param color_mask Bitmask of LEDs to turn on (LED_OFF, LED_RED, LED_GREEN).
 */
void GPIO_LEDSet(uint32_t color_mask);

/* Button, limit switch, and obstacle readers (return 1 when active, 0 otherwise) */
uint32_t GPIO_ReadDriverOpen(void);
uint32_t GPIO_ReadDriverClose(void);
uint32_t GPIO_ReadSecurityOpen(void);
uint32_t GPIO_ReadSecurityClose(void);
uint32_t GPIO_ReadOpenLimit(void);
uint32_t GPIO_ReadClosedLimit(void);
uint32_t GPIO_ReadObstacle(void);

#endif /* GPIO_DRIVER_H */
