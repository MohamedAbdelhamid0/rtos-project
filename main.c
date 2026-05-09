/*
 * main.c - Smart Parking Garage Gate System using FreeRTOS (TM4C123GH6PM)
 *
 * RGB LED (on-board):
 *   PF1 = RED
 *   PF2 = BLUE
 *   PF3 = GREEN
 *
 * Buttons:
 *   PF4 -> RED                  (pull-up,   active-low : on-board SW1)
 *   PE0 -> BLUE                 (pull-down, active-high)
 *   PE1 -> GREEN                (pull-down, active-high)
 *   PB0 -> RED + BLUE           (pull-down, active-high)
 *   PB1 -> RED + GREEN          (pull-down, active-high)
 *   PD0 -> BLUE + GREEN         (pull-down, active-high)
 *   PD1 -> RED + BLUE + GREEN   (pull-down, active-high)
 *
 * Press a button once to toggle its color bits ON; press again to toggle OFF.
 * Multiple buttons' contributions are XOR-combined into the LED state.
 */

#include <stdint.h>
#include <string.h>
#include <stdio.h>
#include <stdarg.h>
#include "tm4c123gh6pm.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"

#define LED_RED      (1U << 1)
#define LED_BLUE     (1U << 2)
#define LED_GREEN    (1U << 3)
#define LED_MASK     (LED_RED | LED_BLUE | LED_GREEN)

#define BTN_PF4      (1U << 4)
#define BTN_PE0      (1U << 0)
#define BTN_PE1      (1U << 1)
#define BTN_PB0      (1U << 0)
#define BTN_PB1      (1U << 1)
#define BTN_PD0      (1U << 0)
#define BTN_PD1      (1U << 1)

#define RCGCGPIO_B   (1U << 1)
#define RCGCGPIO_D   (1U << 3)
#define RCGCGPIO_E   (1U << 4)
#define RCGCGPIO_F   (1U << 5)
#define RCGCGPIO_ALL (RCGCGPIO_B | RCGCGPIO_D | RCGCGPIO_E | RCGCGPIO_F)

typedef enum {
    IDLE_CLOSED = 0,
    OPENING,
    IDLE_OPEN,
    CLOSING,
    STOPPED_MIDWAY,
    REVERSING
} GateState;

typedef enum {
    BTN_DRIVER_OPEN = 0,
    BTN_DRIVER_CLOSE,
    BTN_SECURITY_OPEN,
    BTN_SECURITY_CLOSE,
    BTN_OPEN_LIMIT,
    BTN_CLOSED_LIMIT,
    BTN_OBSTACLE
} ButtonEvent;

typedef struct {
    ButtonEvent btn;
    uint32_t pressed;
    uint32_t press_duration_ms;
} QueueMessage;

static QueueHandle_t button_queue = NULL;
static SemaphoreHandle_t open_limit_sem = NULL;
static SemaphoreHandle_t closed_limit_sem = NULL;
static SemaphoreHandle_t obstacle_sem = NULL;
static SemaphoreHandle_t gate_mutex = NULL;

static GateState gate_state = IDLE_CLOSED;
static uint32_t obstacle_detected = 0;
static uint32_t manual_mode = 0;
static uint32_t auto_mode = 0;

static void GPIO_Init(void)
{
    SYSCTL_RCGCGPIO_R |= RCGCGPIO_ALL;
    while ((SYSCTL_PRGPIO_R & RCGCGPIO_ALL) != RCGCGPIO_ALL) { }

    GPIO_PORTF_AMSEL_R &= ~(BTN_PF4 | LED_MASK);
    GPIO_PORTF_PCTL_R  &= ~0x000FFFF0U;
    GPIO_PORTF_AFSEL_R &= ~(BTN_PF4 | LED_MASK);

    GPIO_PORTF_DIR_R   |=  LED_MASK;
    GPIO_PORTF_DIR_R   &= ~BTN_PF4;

    GPIO_PORTF_PUR_R   |=  BTN_PF4;
    GPIO_PORTF_DEN_R   |=  BTN_PF4 | LED_MASK;
    GPIO_PORTF_DATA_R  &= ~LED_MASK;

    GPIO_PORTE_AMSEL_R &= ~(BTN_PE0 | BTN_PE1);
    GPIO_PORTE_PCTL_R  &= ~0x000000FFU;
    GPIO_PORTE_AFSEL_R &= ~(BTN_PE0 | BTN_PE1);
    GPIO_PORTE_DIR_R   &= ~(BTN_PE0 | BTN_PE1);
    GPIO_PORTE_PDR_R   |=  (BTN_PE0 | BTN_PE1);
    GPIO_PORTE_DEN_R   |=  (BTN_PE0 | BTN_PE1);

    GPIO_PORTB_AMSEL_R &= ~(BTN_PB0 | BTN_PB1);
    GPIO_PORTB_PCTL_R  &= ~0x000000FFU;
    GPIO_PORTB_AFSEL_R &= ~(BTN_PB0 | BTN_PB1);
    GPIO_PORTB_DIR_R   &= ~(BTN_PB0 | BTN_PB1);
    GPIO_PORTB_PDR_R   |=  (BTN_PB0 | BTN_PB1);
    GPIO_PORTB_DEN_R   |=  (BTN_PB0 | BTN_PB1);

    GPIO_PORTD_AMSEL_R &= ~(BTN_PD0 | BTN_PD1);
    GPIO_PORTD_PCTL_R  &= ~0x000000FFU;
    GPIO_PORTD_AFSEL_R &= ~(BTN_PD0 | BTN_PD1);
    GPIO_PORTD_DIR_R   &= ~(BTN_PD0 | BTN_PD1);
    GPIO_PORTD_PDR_R   |=  (BTN_PD0 | BTN_PD1);
    GPIO_PORTD_DEN_R   |=  (BTN_PD0 | BTN_PD1);
}

static void UART_Init(void)
{
}

static void Debug_Print(const char *fmt, ...)
{
    (void)fmt;
}

static inline uint32_t Btn_PF4(void) { return (GPIO_PORTF_DATA_R & BTN_PF4) == 0; }
static inline uint32_t Btn_PE0(void) { return (GPIO_PORTE_DATA_R & BTN_PE0) != 0; }
static inline uint32_t Btn_PE1(void) { return (GPIO_PORTE_DATA_R & BTN_PE1) != 0; }
static inline uint32_t Btn_PB0(void) { return (GPIO_PORTB_DATA_R & BTN_PB0) != 0; }
static inline uint32_t Btn_PB1(void) { return (GPIO_PORTB_DATA_R & BTN_PB1) != 0; }
static inline uint32_t Btn_PD0(void) { return (GPIO_PORTD_DATA_R & BTN_PD0) != 0; }
static inline uint32_t Btn_PD1(void) { return (GPIO_PORTD_DATA_R & BTN_PD1) != 0; }

static void LED_Set(uint32_t color_mask)
{
    GPIO_PORTF_DATA_R = (GPIO_PORTF_DATA_R & ~LED_MASK) | (color_mask & LED_MASK);
}

static void Delay_ms(uint32_t ms)
{
    volatile uint32_t i;
    while (ms--) { for (i = 0; i < 4000; i++) { } }
}

void vInputTask(void *pvParameters)
{
    uint32_t prev[7] = {0};
    uint32_t debounce_count[7] = {0};
    TickType_t press_time[7] = {0};
    const uint32_t DEBOUNCE_THRESHOLD = 3;

    (void)pvParameters;

    while (1) {
        uint32_t cur[7];
        uint32_t i;

        cur[0] = Btn_PE0();
        cur[1] = Btn_PE1();
        cur[2] = Btn_PB0();
        cur[3] = Btn_PB1();
        cur[4] = Btn_PD0();
        cur[5] = Btn_PD1();
        cur[6] = Btn_PF4();

        for (i = 0; i < 7; i++) {
            if (cur[i] == prev[i]) {
                debounce_count[i]++;
                if (debounce_count[i] >= DEBOUNCE_THRESHOLD) {
                    if (cur[i] && !prev[i]) {
                        press_time[i] = xTaskGetTickCount();
                        QueueMessage msg;
                        msg.btn = (ButtonEvent)i;
                        msg.pressed = 1;
                        msg.press_duration_ms = 0;
                        xQueueSend(button_queue, &msg, 0);
                        prev[i] = cur[i];
                        debounce_count[i] = 0;
                    } else if (!cur[i] && prev[i]) {
                        TickType_t current_tick = xTaskGetTickCount();
                        TickType_t duration_ticks = current_tick - press_time[i];
                        uint32_t duration_ms = (duration_ticks * 1000) / configTICK_RATE_HZ;
                        
                        QueueMessage msg;
                        msg.btn = (ButtonEvent)i;
                        msg.pressed = 0;
                        msg.press_duration_ms = duration_ms;
                        xQueueSend(button_queue, &msg, 0);
                        prev[i] = cur[i];
                        debounce_count[i] = 0;
                    }
                }
            } else {
                debounce_count[i] = 0;
            }
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

void vLEDControlTask(void *pvParameters)
{
    (void)pvParameters;

    while (1) {
        xSemaphoreTake(gate_mutex, portMAX_DELAY);
        
        switch (gate_state) {
            case OPENING:
            case REVERSING:
                LED_Set(LED_GREEN);
                break;
            case CLOSING:
                LED_Set(LED_RED);
                break;
            default:
                LED_Set(0);
                break;
        }
        
        xSemaphoreGive(gate_mutex);
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

void vSafetyTask(void *pvParameters)
{
    (void)pvParameters;

    while (1) {
        xSemaphoreTake(gate_mutex, portMAX_DELAY);
        
        if (obstacle_detected && gate_state == CLOSING) {
            gate_state = REVERSING;
            obstacle_detected = 0;
        }
        
        xSemaphoreGive(gate_mutex);
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

void vGateControlTask(void *pvParameters)
{
    (void)pvParameters;

    QueueMessage msg;
    uint32_t driver_open = 0;
    uint32_t driver_close = 0;
    uint32_t security_open = 0;
    uint32_t security_close = 0;
    TickType_t reverse_start_time = 0;
    const TickType_t REVERSE_DURATION_MS = 500;
    const uint32_t AUTO_MODE_THRESHOLD_MS = 150;

    Debug_Print("[INIT] System started - State: IDLE_CLOSED\r\n");

    while (1) {
        if (xQueueReceive(button_queue, &msg, pdMS_TO_TICKS(10)) == pdTRUE) {
            if (msg.pressed) {
                switch (msg.btn) {
                    case BTN_DRIVER_OPEN:
                        driver_open = 1;
                        Debug_Print("[BTN] Driver OPEN pressed\r\n");
                        break;
                    case BTN_DRIVER_CLOSE:
                        driver_close = 1;
                        Debug_Print("[BTN] Driver CLOSE pressed\r\n");
                        break;
                    case BTN_SECURITY_OPEN:
                        security_open = 1;
                        Debug_Print("[BTN] Security OPEN pressed (PRIORITY)\r\n");
                        break;
                    case BTN_SECURITY_CLOSE:
                        security_close = 1;
                        Debug_Print("[BTN] Security CLOSE pressed (PRIORITY)\r\n");
                        break;
                    case BTN_OPEN_LIMIT:
                        Debug_Print("[LIMIT] Open Limit detected\r\n");
                        xSemaphoreGive(open_limit_sem);
                        break;
                    case BTN_CLOSED_LIMIT:
                        Debug_Print("[LIMIT] Closed Limit detected\r\n");
                        xSemaphoreGive(closed_limit_sem);
                        break;
                    case BTN_OBSTACLE:
                        obstacle_detected = 1;
                        Debug_Print("[SAFETY] Obstacle detected!\r\n");
                        break;
                    default:
                        break;
                }
            } else {
                if (msg.press_duration_ms >= AUTO_MODE_THRESHOLD_MS) {
                    xSemaphoreTake(gate_mutex, portMAX_DELAY);
                    
                    if (gate_state == OPENING || gate_state == CLOSING) {
                        gate_state = STOPPED_MIDWAY;
                        Debug_Print("[MANUAL] Button released - Gate stopped at STOPPED_MIDWAY\r\n");
                    }
                    
                    xSemaphoreGive(gate_mutex);
                    
                    switch (msg.btn) {
                        case BTN_DRIVER_OPEN:
                            driver_open = 0;
                            break;
                        case BTN_DRIVER_CLOSE:
                            driver_close = 0;
                            break;
                        case BTN_SECURITY_OPEN:
                            security_open = 0;
                            break;
                        case BTN_SECURITY_CLOSE:
                            security_close = 0;
                            break;
                        default:
                            break;
                    }
                }
            }
        }

        xSemaphoreTake(gate_mutex, portMAX_DELAY);

        if (gate_state == REVERSING) {
            TickType_t current_time = xTaskGetTickCount();
            if (reverse_start_time == 0) {
                reverse_start_time = current_time;
            }
            if ((current_time - reverse_start_time) >= pdMS_TO_TICKS(REVERSE_DURATION_MS)) {
                gate_state = STOPPED_MIDWAY;
                reverse_start_time = 0;
                driver_open = 0;
                driver_close = 0;
                security_open = 0;
                security_close = 0;
                Debug_Print("[REVERSING] Reversal complete - Gate stopped at STOPPED_MIDWAY\r\n");
            }
        } else {
            reverse_start_time = 0;

            if (security_open && security_close) {
                gate_state = STOPPED_MIDWAY;
                driver_open = 0;
                driver_close = 0;
                Debug_Print("[STATE] Security conflict (OPEN+CLOSE) - Stopped\r\n");
            } else if (driver_open && driver_close) {
                gate_state = STOPPED_MIDWAY;
                Debug_Print("[STATE] Driver conflict (OPEN+CLOSE) - Stopped\r\n");
            } else if (security_open && driver_close) {
                gate_state = OPENING;
                driver_open = 0;
                driver_close = 0;
                Debug_Print("[STATE] Security OPEN overrides Driver CLOSE - OPENING\r\n");
            } else if (security_close && driver_open) {
                gate_state = CLOSING;
                driver_open = 0;
                driver_close = 0;
                Debug_Print("[STATE] Security CLOSE overrides Driver OPEN - CLOSING\r\n");
            } else if (security_open || driver_open) {
                if (gate_state == IDLE_CLOSED) {
                    gate_state = OPENING;
                    Debug_Print("[STATE] Transition: IDLE_CLOSED -> OPENING\r\n");
                } else if (gate_state == CLOSING) {
                    gate_state = STOPPED_MIDWAY;
                    Debug_Print("[STATE] Button released while closing - STOPPED_MIDWAY\r\n");
                } else if (gate_state == STOPPED_MIDWAY) {
                    gate_state = OPENING;
                    Debug_Print("[STATE] Resume from STOPPED_MIDWAY -> OPENING\r\n");
                }
                driver_open = 0;
                security_open = 0;
            } else if (security_close || driver_close) {
                if (gate_state == IDLE_OPEN) {
                    gate_state = CLOSING;
                    Debug_Print("[STATE] Transition: IDLE_OPEN -> CLOSING\r\n");
                } else if (gate_state == OPENING) {
                    gate_state = STOPPED_MIDWAY;
                    Debug_Print("[STATE] Button released while opening - STOPPED_MIDWAY\r\n");
                } else if (gate_state == STOPPED_MIDWAY) {
                    gate_state = CLOSING;
                    Debug_Print("[STATE] Resume from STOPPED_MIDWAY -> CLOSING\r\n");
                }
                driver_close = 0;
                security_close = 0;
            }

            if (gate_state == OPENING) {
                if (xSemaphoreTake(open_limit_sem, pdMS_TO_TICKS(5)) == pdTRUE) {
                    gate_state = IDLE_OPEN;
                    Debug_Print("[STATE] Transition: OPENING -> IDLE_OPEN (Limit reached)\r\n");
                }
            } else if (gate_state == CLOSING) {
                if (xSemaphoreTake(closed_limit_sem, pdMS_TO_TICKS(5)) == pdTRUE) {
                    gate_state = IDLE_CLOSED;
                    Debug_Print("[STATE] Transition: CLOSING -> IDLE_CLOSED (Limit reached)\r\n");
                }
            }
        }

        xSemaphoreGive(gate_mutex);
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

int main(void)
{
    GPIO_Init();
    UART_Init();
    LED_Set(0);

    button_queue = xQueueCreate(20, sizeof(QueueMessage));
    open_limit_sem = xSemaphoreCreateBinary();
    closed_limit_sem = xSemaphoreCreateBinary();
    obstacle_sem = xSemaphoreCreateBinary();
    gate_mutex = xSemaphoreCreateMutex();

    xTaskCreate(vInputTask, "InputTask", 128, NULL, 3, NULL);
    xTaskCreate(vGateControlTask, "GateControlTask", 256, NULL, 2, NULL);
    xTaskCreate(vLEDControlTask, "LEDControlTask", 128, NULL, 2, NULL);
    xTaskCreate(vSafetyTask, "SafetyTask", 128, NULL, 4, NULL);

    vTaskStartScheduler();

    while (1) {
    }

    return 0;
}
