/**
 * @file    gpio_driver.c
 * @brief   Bare-metal GPIO driver for Tiva-C TM4C123GH6PM buttons, limit
 *          switches, obstacle sensor, and status LEDs.
 */

#include "gpio_driver.h"
#include "board_config.h"
#include "tm4c123gh6pm.h"

void GPIO_Init(void)
{
    SYSCTL_RCGCGPIO_R |= RCGCGPIO_ALL;
    while ((SYSCTL_PRGPIO_R & RCGCGPIO_ALL) != RCGCGPIO_ALL) {
        /* Wait for GPIO port clocks to stabilize */
    }

    /* Port F: LEDs (PF1, PF3) + Obstacle SW1 (PF4, active-low with pull-up) */
    GPIO_PORTF_LOCK_R   = GPIO_LOCK_KEY;
    GPIO_PORTF_CR_R    |= (LED_MASK | BTN_OBSTACLE_PIN);
    GPIO_PORTF_AMSEL_R &= ~(LED_MASK | BTN_OBSTACLE_PIN);
    GPIO_PORTF_PCTL_R  &= ~0x000F0FF0U;
    GPIO_PORTF_AFSEL_R &= ~(LED_MASK | BTN_OBSTACLE_PIN);
    GPIO_PORTF_DIR_R   |= LED_MASK;
    GPIO_PORTF_DIR_R   &= ~BTN_OBSTACLE_PIN;
    GPIO_PORTF_PUR_R   |= BTN_OBSTACLE_PIN;
    GPIO_PORTF_DEN_R   |= (LED_MASK | BTN_OBSTACLE_PIN);
    GPIO_PORTF_DATA_R  &= ~LED_MASK;

    /* Port E: PE1 Driver OPEN (pull-down, active-high) */
    GPIO_PORTE_AMSEL_R &= ~BTN_DRIVER_OPEN_PIN;
    GPIO_PORTE_PCTL_R  &= ~0x000000F0U;
    GPIO_PORTE_AFSEL_R &= ~BTN_DRIVER_OPEN_PIN;
    GPIO_PORTE_DIR_R   &= ~BTN_DRIVER_OPEN_PIN;
    GPIO_PORTE_PDR_R   |= BTN_DRIVER_OPEN_PIN;
    GPIO_PORTE_DEN_R   |= BTN_DRIVER_OPEN_PIN;

    /* Port B: PB0 Driver CLOSE, PB1 Security OPEN (pull-down, active-high) */
    GPIO_PORTB_AMSEL_R &= ~(BTN_DRIVER_CLOSE_PIN | BTN_SECURITY_OPEN_PIN);
    GPIO_PORTB_PCTL_R  &= ~0x000000FFU;
    GPIO_PORTB_AFSEL_R &= ~(BTN_DRIVER_CLOSE_PIN | BTN_SECURITY_OPEN_PIN);
    GPIO_PORTB_DIR_R   &= ~(BTN_DRIVER_CLOSE_PIN | BTN_SECURITY_OPEN_PIN);
    GPIO_PORTB_PDR_R   |= (BTN_DRIVER_CLOSE_PIN | BTN_SECURITY_OPEN_PIN);
    GPIO_PORTB_DEN_R   |= (BTN_DRIVER_CLOSE_PIN | BTN_SECURITY_OPEN_PIN);

    /* Port D: PD0 Security CLOSE, PD1 Open Limit, PD2 Closed Limit (pull-down) */
    GPIO_PORTD_LOCK_R   = GPIO_LOCK_KEY;
    GPIO_PORTD_CR_R    |= (BTN_SECURITY_CLOSE_PIN | BTN_OPEN_LIMIT_PIN | BTN_CLOSED_LIMIT_PIN);
    GPIO_PORTD_AMSEL_R &= ~(BTN_SECURITY_CLOSE_PIN | BTN_OPEN_LIMIT_PIN | BTN_CLOSED_LIMIT_PIN);
    GPIO_PORTD_PCTL_R  &= ~0x00000FFFU;
    GPIO_PORTD_AFSEL_R &= ~(BTN_SECURITY_CLOSE_PIN | BTN_OPEN_LIMIT_PIN | BTN_CLOSED_LIMIT_PIN);
    GPIO_PORTD_DIR_R   &= ~(BTN_SECURITY_CLOSE_PIN | BTN_OPEN_LIMIT_PIN | BTN_CLOSED_LIMIT_PIN);
    GPIO_PORTD_PDR_R   |= (BTN_SECURITY_CLOSE_PIN | BTN_OPEN_LIMIT_PIN | BTN_CLOSED_LIMIT_PIN);
    GPIO_PORTD_DEN_R   |= (BTN_SECURITY_CLOSE_PIN | BTN_OPEN_LIMIT_PIN | BTN_CLOSED_LIMIT_PIN);
}

void GPIO_LEDSet(uint32_t color_mask)
{
    GPIO_PORTF_DATA_R = (GPIO_PORTF_DATA_R & ~LED_MASK) | (color_mask & LED_MASK);
}

uint32_t GPIO_ReadDriverOpen(void)
{
    return ((GPIO_PORTE_DATA_R & BTN_DRIVER_OPEN_PIN) != 0U) ? 1U : 0U;
}

uint32_t GPIO_ReadDriverClose(void)
{
    return ((GPIO_PORTB_DATA_R & BTN_DRIVER_CLOSE_PIN) != 0U) ? 1U : 0U;
}

uint32_t GPIO_ReadSecurityOpen(void)
{
    return ((GPIO_PORTB_DATA_R & BTN_SECURITY_OPEN_PIN) != 0U) ? 1U : 0U;
}

uint32_t GPIO_ReadSecurityClose(void)
{
    return ((GPIO_PORTD_DATA_R & BTN_SECURITY_CLOSE_PIN) != 0U) ? 1U : 0U;
}

uint32_t GPIO_ReadOpenLimit(void)
{
    return ((GPIO_PORTD_DATA_R & BTN_OPEN_LIMIT_PIN) != 0U) ? 1U : 0U;
}

uint32_t GPIO_ReadClosedLimit(void)
{
    return ((GPIO_PORTD_DATA_R & BTN_CLOSED_LIMIT_PIN) != 0U) ? 1U : 0U;
}

uint32_t GPIO_ReadObstacle(void)
{
    /* On-board SW1 (PF4) is active-low */
    return ((GPIO_PORTF_DATA_R & BTN_OBSTACLE_PIN) == 0U) ? 1U : 0U;
}
