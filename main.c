/*
 * Smart Parking Garage Gate System - FreeRTOS
 * Board: Tiva-C TM4C123GH6PM
 *
 * Buttons:
 * PE1 = Driver OPEN
 * PB0 = Driver CLOSE
 * PB1 = Security OPEN
 * PD0 = Security CLOSE
 * PD1 = Open Limit
 * PD2 = Closed Limit
 * PF4 = Obstacle / SW1 active-low
 *
 * On-board LEDs:
 * PF1 = Red LED   = Closing
 * PF3 = Green LED = Opening / Reversing
 */

#include <stdint.h>
#include "tm4c123gh6pm.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"

/* -- LEDs ----------------------------------------------------------------- */
#define LED_RED      (1U << 1)   /* PF1 */
#define LED_GREEN    (1U << 3)   /* PF3 */
#define LED_MASK     (LED_RED | LED_GREEN)

/* -- Button pins ---------------------------------------------------------- */
#define BTN_DRIVER_OPEN_PIN       (1U << 1)   /* PE1 */
#define BTN_DRIVER_CLOSE_PIN      (1U << 0)   /* PB0 */
#define BTN_SECURITY_OPEN_PIN     (1U << 1)   /* PB1 */
#define BTN_SECURITY_CLOSE_PIN    (1U << 0)   /* PD0 */
#define BTN_OPEN_LIMIT_PIN        (1U << 1)   /* PD1 */
#define BTN_CLOSED_LIMIT_PIN      (1U << 2)   /* PD2 */
#define BTN_OBSTACLE_PIN          (1U << 4)   /* PF4 � active-low onboard SW1 */

/* -- Clock-gate bits ------------------------------------------------------ */
#define RCGCGPIO_B   (1U << 1)
#define RCGCGPIO_D   (1U << 3)
#define RCGCGPIO_E   (1U << 4)
#define RCGCGPIO_F   (1U << 5)
#define RCGCGPIO_ALL (RCGCGPIO_B | RCGCGPIO_D | RCGCGPIO_E | RCGCGPIO_F)

/* -- Timing constants ----------------------------------------------------- */
#define SHORT_PRESS_MS   700U   /* < this ? auto (one-touch) mode            */
#define DEBOUNCE_SAMPLES   3U   /* consecutive identical reads needed         */
#define REVERSE_TIME_MS  500U   /* obstacle reverse duration                  */

/* -- Gate states ---------------------------------------------------------- */
typedef enum {
    IDLE_CLOSED = 0,
    OPENING,
    IDLE_OPEN,
    CLOSING,
    STOPPED_MIDWAY,
    REVERSING
} GateState;

/* -- Button identifiers --------------------------------------------------- */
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

/* -- Queue message -------------------------------------------------------- */
typedef struct {
    ButtonEvent btn;
    uint32_t    pressed;            /* 1 = press, 0 = release               */
    uint32_t    press_duration_ms;  /* valid only on release                 */
} QueueMessage;

/* -- RTOS handles --------------------------------------------------------- */
static QueueHandle_t     button_queue    = NULL;
static SemaphoreHandle_t gate_mutex      = NULL;
static SemaphoreHandle_t open_limit_sem  = NULL;  /* signalled by Input task */
static SemaphoreHandle_t close_limit_sem = NULL;  /* signalled by Input task */

/* -- Shared state (protected by gate_mutex) ------------------------------- */
static volatile GateState gate_state        = IDLE_CLOSED;
static volatile uint32_t  driver_open_held  = 0;
static volatile uint32_t  driver_close_held = 0;
static volatile uint32_t  security_open_held  = 0;
static volatile uint32_t  security_close_held = 0;
static volatile TickType_t reverse_start_tick = 0;

/* ---------------------------------------------------------------------------
 * Hardware initialisation
 * ---------------------------------------------------------------------------*/
static void GPIO_Init(void)
{
    SYSCTL_RCGCGPIO_R |= RCGCGPIO_ALL;
    while ((SYSCTL_PRGPIO_R & RCGCGPIO_ALL) != RCGCGPIO_ALL) {}

    /* -- Port F: LEDs (PF1, PF3) + Obstacle SW1 (PF4, active-low) -------- */
    GPIO_PORTF_LOCK_R  = 0x4C4F434BU;
    GPIO_PORTF_CR_R   |= LED_MASK | BTN_OBSTACLE_PIN;
    GPIO_PORTF_AMSEL_R &= ~(LED_MASK | BTN_OBSTACLE_PIN);
    GPIO_PORTF_PCTL_R  &= ~0x000F0FF0U;
    GPIO_PORTF_AFSEL_R &= ~(LED_MASK | BTN_OBSTACLE_PIN);
    GPIO_PORTF_DIR_R   |=  LED_MASK;
    GPIO_PORTF_DIR_R   &= ~BTN_OBSTACLE_PIN;
    GPIO_PORTF_PUR_R   |=  BTN_OBSTACLE_PIN;   /* pull-up; pressed = logic 0 */
    GPIO_PORTF_DEN_R   |=  LED_MASK | BTN_OBSTACLE_PIN;
    GPIO_PORTF_DATA_R  &= ~LED_MASK;           /* LEDs off                   */

    /* -- Port E: PE1 Driver Open (pull-down, active-high) ---------------- */
    GPIO_PORTE_AMSEL_R &= ~BTN_DRIVER_OPEN_PIN;
    GPIO_PORTE_PCTL_R  &= ~0x000000F0U;
    GPIO_PORTE_AFSEL_R &= ~BTN_DRIVER_OPEN_PIN;
    GPIO_PORTE_DIR_R   &= ~BTN_DRIVER_OPEN_PIN;
    GPIO_PORTE_PDR_R   |=  BTN_DRIVER_OPEN_PIN;
    GPIO_PORTE_DEN_R   |=  BTN_DRIVER_OPEN_PIN;

    /* -- Port B: PB0 Driver Close, PB1 Security Open (pull-down) --------- */
    GPIO_PORTB_AMSEL_R &= ~(BTN_DRIVER_CLOSE_PIN | BTN_SECURITY_OPEN_PIN);
    GPIO_PORTB_PCTL_R  &= ~0x000000FFU;
    GPIO_PORTB_AFSEL_R &= ~(BTN_DRIVER_CLOSE_PIN | BTN_SECURITY_OPEN_PIN);
    GPIO_PORTB_DIR_R   &= ~(BTN_DRIVER_CLOSE_PIN | BTN_SECURITY_OPEN_PIN);
    GPIO_PORTB_PDR_R   |=  (BTN_DRIVER_CLOSE_PIN | BTN_SECURITY_OPEN_PIN);
    GPIO_PORTB_DEN_R   |=  (BTN_DRIVER_CLOSE_PIN | BTN_SECURITY_OPEN_PIN);

    /* -- Port D: PD0 Sec-Close, PD1 Open-Limit, PD2 Closed-Limit --------- */
    GPIO_PORTD_LOCK_R  = 0x4C4F434BU;
    GPIO_PORTD_CR_R   |= BTN_SECURITY_CLOSE_PIN | BTN_OPEN_LIMIT_PIN | BTN_CLOSED_LIMIT_PIN;
    GPIO_PORTD_AMSEL_R &= ~(BTN_SECURITY_CLOSE_PIN | BTN_OPEN_LIMIT_PIN | BTN_CLOSED_LIMIT_PIN);
    GPIO_PORTD_PCTL_R  &= ~0x00000FFFU;
    GPIO_PORTD_AFSEL_R &= ~(BTN_SECURITY_CLOSE_PIN | BTN_OPEN_LIMIT_PIN | BTN_CLOSED_LIMIT_PIN);
    GPIO_PORTD_DIR_R   &= ~(BTN_SECURITY_CLOSE_PIN | BTN_OPEN_LIMIT_PIN | BTN_CLOSED_LIMIT_PIN);
    GPIO_PORTD_PDR_R   |=  (BTN_SECURITY_CLOSE_PIN | BTN_OPEN_LIMIT_PIN | BTN_CLOSED_LIMIT_PIN);
    GPIO_PORTD_DEN_R   |=  (BTN_SECURITY_CLOSE_PIN | BTN_OPEN_LIMIT_PIN | BTN_CLOSED_LIMIT_PIN);
}

/* ---------------------------------------------------------------------------
 * GPIO read helpers
 * ---------------------------------------------------------------------------*/
static inline uint32_t Read_DriverOpen(void)
{
    return (GPIO_PORTE_DATA_R & BTN_DRIVER_OPEN_PIN)    != 0U;
}
static inline uint32_t Read_DriverClose(void)
{
    return (GPIO_PORTB_DATA_R & BTN_DRIVER_CLOSE_PIN)   != 0U;
}
static inline uint32_t Read_SecurityOpen(void)
{
    return (GPIO_PORTB_DATA_R & BTN_SECURITY_OPEN_PIN)  != 0U;
}
static inline uint32_t Read_SecurityClose(void)
{
    return (GPIO_PORTD_DATA_R & BTN_SECURITY_CLOSE_PIN) != 0U;
}
static inline uint32_t Read_OpenLimit(void)
{
    return (GPIO_PORTD_DATA_R & BTN_OPEN_LIMIT_PIN)     != 0U;
}
static inline uint32_t Read_ClosedLimit(void)
{
    return (GPIO_PORTD_DATA_R & BTN_CLOSED_LIMIT_PIN)   != 0U;
}
static inline uint32_t Read_Obstacle(void)
{
    /* active-low */
    return (GPIO_PORTF_DATA_R & BTN_OBSTACLE_PIN) == 0U;
}

/* ---------------------------------------------------------------------------
 * LED helper
 * ---------------------------------------------------------------------------*/
static void LED_Set(uint32_t color)
{
    GPIO_PORTF_DATA_R = (GPIO_PORTF_DATA_R & ~LED_MASK) | (color & LED_MASK);
}

/* ---------------------------------------------------------------------------
 * Priority / conflict resolver
 * Called only after open/close button events, NOT after limit/obstacle events.
 * Assumes gate_mutex is already held by the caller.
 * ---------------------------------------------------------------------------*/
static void Apply_Priority_And_Conflicts(void)
{
    /* Same-panel conflict ? safe stop */
    if (driver_open_held && driver_close_held) {
        gate_state = STOPPED_MIDWAY;
        return;
    }
    if (security_open_held && security_close_held) {
        gate_state = STOPPED_MIDWAY;
        return;
    }

    /* Cross-panel: security wins */
    if (security_open_held && driver_close_held) {
        gate_state = OPENING;
        return;
    }
    if (security_close_held && driver_open_held) {
        gate_state = CLOSING;
        return;
    }
}

/* ---------------------------------------------------------------------------
 * TASK 1 � Input Task  (priority 4 � High)
 *
 * Debounces all 7 buttons.
 * For limit buttons also gives the dedicated binary semaphores so the
 * Safety Task can react immediately.
 * ---------------------------------------------------------------------------*/
void vInputTask(void *pvParameters)
{
    uint32_t  raw[BTN_COUNT]       = {0};
    uint32_t  last_raw[BTN_COUNT]  = {0};
    uint32_t  stable[BTN_COUNT]    = {0};
    uint32_t  count[BTN_COUNT]     = {0};
    TickType_t press_tick[BTN_COUNT] = {0};

    (void)pvParameters;

    while (1)
    {
        raw[BTN_DRIVER_OPEN]    = Read_DriverOpen();
        raw[BTN_DRIVER_CLOSE]   = Read_DriverClose();
        raw[BTN_SECURITY_OPEN]  = Read_SecurityOpen();
        raw[BTN_SECURITY_CLOSE] = Read_SecurityClose();
        raw[BTN_OPEN_LIMIT]     = Read_OpenLimit();
        raw[BTN_CLOSED_LIMIT]   = Read_ClosedLimit();
        raw[BTN_OBSTACLE]       = Read_Obstacle();

        for (uint32_t i = 0U; i < (uint32_t)BTN_COUNT; i++)
        {
            if (raw[i] == last_raw[i]) {
                if (count[i] < DEBOUNCE_SAMPLES) { count[i]++; }
            } else {
                count[i]    = 0U;
                last_raw[i] = raw[i];
            }

            if ((count[i] >= DEBOUNCE_SAMPLES) && (raw[i] != stable[i]))
            {
                stable[i] = raw[i];

                QueueMessage msg;
                msg.btn     = (ButtonEvent)i;
                msg.pressed = stable[i];

                if (stable[i]) {
                    press_tick[i]         = xTaskGetTickCount();
                    msg.press_duration_ms = 0U;
                } else {
                    TickType_t now        = xTaskGetTickCount();
                    msg.press_duration_ms =
                        ((now - press_tick[i]) * 1000U) / (uint32_t)configTICK_RATE_HZ;
                }

                /* Signal limit semaphores immediately on press */
                if (stable[i]) {
                    if ((ButtonEvent)i == BTN_OPEN_LIMIT) {
                        xSemaphoreGive(open_limit_sem);
                    } else if ((ButtonEvent)i == BTN_CLOSED_LIMIT) {
                        xSemaphoreGive(close_limit_sem);
                    }
                }

                xQueueSend(button_queue, &msg, 0);
            }
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

/* ---------------------------------------------------------------------------
 * TASK 2 � Safety Task  (priority 5 � Highest)
 *
 * Directly polls the obstacle pin and monitors the limit semaphores.
 * Bypasses the queue for immediate reaction.
 * ---------------------------------------------------------------------------*/
void vSafetyTask(void *pvParameters)
{
    (void)pvParameters;

    while (1)
    {
        /* -- Obstacle detection ------------------------------------------- */
        if (Read_Obstacle())
        {
            xSemaphoreTake(gate_mutex, portMAX_DELAY);

            if (gate_state == CLOSING)
            {
                /* Clear any held close flags so priority resolver cannot
                   re-assert CLOSING while we are reversing */
                driver_close_held   = 0U;
                security_close_held = 0U;

                gate_state         = REVERSING;
                reverse_start_tick = xTaskGetTickCount();
            }

            xSemaphoreGive(gate_mutex);

            /* Wait for obstacle to clear before sampling again */
            while (Read_Obstacle()) {
                vTaskDelay(pdMS_TO_TICKS(10));
            }
        }

        /* -- Reverse timeout ---------------------------------------------- */
        xSemaphoreTake(gate_mutex, portMAX_DELAY);
        if (gate_state == REVERSING) {
            if ((xTaskGetTickCount() - reverse_start_tick) >=
                pdMS_TO_TICKS(REVERSE_TIME_MS))
            {
                gate_state = STOPPED_MIDWAY;
            }
        }
        xSemaphoreGive(gate_mutex);

        /* -- Open-limit semaphore ------------------------------------------ */
        if (xSemaphoreTake(open_limit_sem, 0) == pdTRUE)
        {
            xSemaphoreTake(gate_mutex, portMAX_DELAY);
            if (gate_state == OPENING || gate_state == REVERSING) {
                gate_state = IDLE_OPEN;
            }
            xSemaphoreGive(gate_mutex);
        }

        /* -- Closed-limit semaphore --------------------------------------- */
        if (xSemaphoreTake(close_limit_sem, 0) == pdTRUE)
        {
            xSemaphoreTake(gate_mutex, portMAX_DELAY);
            if (gate_state == CLOSING) {
                gate_state = IDLE_CLOSED;
            }
            xSemaphoreGive(gate_mutex);
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

/* ---------------------------------------------------------------------------
 * TASK 3 � Gate Control Task  (priority 3 � Medium)
 *
 * Consumes button events from the queue and drives the state machine.
 * Does NOT handle obstacle or limit events (Safety Task owns those).
 * ---------------------------------------------------------------------------*/
void vGateControlTask(void *pvParameters)
{
    QueueMessage msg;
    uint8_t call_priority_resolver = 0U;

    (void)pvParameters;

    while (1)
    {
        while (xQueueReceive(button_queue, &msg, 0) == pdTRUE)
        {
            call_priority_resolver = 0U;

            xSemaphoreTake(gate_mutex, portMAX_DELAY);

            switch (msg.btn)
            {
                /* -- Driver OPEN ---------------------------------------- */
                case BTN_DRIVER_OPEN:
                    driver_open_held = msg.pressed;

                    if (msg.pressed)
                    {
                        /* Press: start opening (manual or auto � direction set) */
                        gate_state = OPENING;
                    }
                    else
                    {
                        /* Release:
                         *   long hold  (>= SHORT_PRESS_MS) ? manual mode ? stop
                         *   short tap  (<  SHORT_PRESS_MS) ? auto mode  ? keep OPENING */
                        if (msg.press_duration_ms >= SHORT_PRESS_MS)
                        {
                            if (gate_state == OPENING) {
                                gate_state = STOPPED_MIDWAY;
                            }
                        }
                        /* short tap: gate_state stays OPENING � auto mode */
                    }
                    call_priority_resolver = 1U;
                    break;

                /* -- Driver CLOSE --------------------------------------- */
                case BTN_DRIVER_CLOSE:
                    driver_close_held = msg.pressed;

                    if (msg.pressed)
                    {
                        gate_state = CLOSING;
                    }
                    else
                    {
                        if (msg.press_duration_ms >= SHORT_PRESS_MS)
                        {
                            if (gate_state == CLOSING) {
                                gate_state = STOPPED_MIDWAY;
                            }
                        }
                    }
                    call_priority_resolver = 1U;
                    break;

                /* -- Security OPEN -------------------------------------- */
                case BTN_SECURITY_OPEN:
                    security_open_held = msg.pressed;

                    if (msg.pressed)
                    {
                        gate_state = OPENING;
                    }
                    else
                    {
                        if (msg.press_duration_ms >= SHORT_PRESS_MS)
                        {
                            if (gate_state == OPENING) {
                                gate_state = STOPPED_MIDWAY;
                            }
                        }
                    }
                    call_priority_resolver = 1U;
                    break;

                /* -- Security CLOSE ------------------------------------- */
                case BTN_SECURITY_CLOSE:
                    security_close_held = msg.pressed;

                    if (msg.pressed)
                    {
                        gate_state = CLOSING;
                    }
                    else
                    {
                        if (msg.press_duration_ms >= SHORT_PRESS_MS)
                        {
                            if (gate_state == CLOSING) {
                                gate_state = STOPPED_MIDWAY;
                            }
                        }
                    }
                    call_priority_resolver = 1U;
                    break;

                /* -- Limit and obstacle events are owned by Safety Task -- */
                case BTN_OPEN_LIMIT:
                case BTN_CLOSED_LIMIT:
                case BTN_OBSTACLE:
                    /* Intentionally ignored here */
                    break;

                default:
                    break;
            }

            /* Only run the resolver for open/close button events */
            if (call_priority_resolver) {
                Apply_Priority_And_Conflicts();
            }

            xSemaphoreGive(gate_mutex);
        }

        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

/* ---------------------------------------------------------------------------
 * TASK 4 � LED Control Task  (priority 2 � Medium-Low)
 * ---------------------------------------------------------------------------*/
void vLEDTask(void *pvParameters)
{
    GateState current_state;

    (void)pvParameters;

    while (1)
    {
        xSemaphoreTake(gate_mutex, portMAX_DELAY);
        current_state = gate_state;
        xSemaphoreGive(gate_mutex);

        switch (current_state)
        {
            case OPENING:
            case REVERSING:
                LED_Set(LED_GREEN);
                break;

            case CLOSING:
                LED_Set(LED_RED);
                break;

            default:                /* IDLE_OPEN, IDLE_CLOSED, STOPPED_MIDWAY */
                LED_Set(0U);
                break;
        }

        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

/* ---------------------------------------------------------------------------
 * main
 * ---------------------------------------------------------------------------*/
int main(void)
{
    GPIO_Init();
    LED_Set(0U);

    /* Create RTOS objects */
    button_queue    = xQueueCreate(20U, sizeof(QueueMessage));
    gate_mutex      = xSemaphoreCreateMutex();
    open_limit_sem  = xSemaphoreCreateBinary();
    close_limit_sem = xSemaphoreCreateBinary();

    if ((button_queue    == NULL) ||
        (gate_mutex      == NULL) ||
        (open_limit_sem  == NULL) ||
        (close_limit_sem == NULL))
    {
        while (1) {}   /* allocation failure � halt */
    }

    /*                  name       stack  param  priority  handle */
    xTaskCreate(vInputTask,       "Input",  128U, NULL, 4U, NULL);
    xTaskCreate(vSafetyTask,      "Safety", 128U, NULL, 5U, NULL);
    xTaskCreate(vGateControlTask, "Gate",   256U, NULL, 3U, NULL);
    xTaskCreate(vLEDTask,         "LED",    128U, NULL, 2U, NULL);

    vTaskStartScheduler();

    while (1) {}
}
