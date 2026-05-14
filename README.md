# Smart Parking Garage Gate System - FreeRTOS

## Overview

A real-time, priority-based gate control system implemented on the Tiva-C TM4C123GH6PM microcontroller using FreeRTOS. The system manages a parking garage gate with multi-panel control, obstacle detection, and safety mechanisms.

## Hardware Setup

**Microcontroller:** Tiva-C TM4C123GH6PM

### Control Buttons
- **PE1** – Driver OPEN
- **PB0** – Driver CLOSE
- **PB1** – Security OPEN
- **PD0** – Security CLOSE
- **PD1** – Open Limit Switch
- **PD2** – Closed Limit Switch
- **PF4** – Obstacle Detection / SW1 (active-low)

### Status LEDs
- **PF1** – Red LED (Closing state)
- **PF3** – Green LED (Opening/Reversing state)

## Gate States

- **IDLE_CLOSED** – Gate fully closed, no motion
- **OPENING** – Gate opening
- **IDLE_OPEN** – Gate fully open, no motion
- **CLOSING** – Gate closing
- **STOPPED_MIDWAY** – Gate stopped between states
- **REVERSING** – Gate reversing due to obstacle detection

## System Architecture

### RTOS Objects
- **Button Queue** – Holds debounced button events (capacity: 20)
- **Gate Mutex** – Protects shared gate state
- **Open Limit Semaphore** – Signaled when open limit is reached
- **Close Limit Semaphore** – Signaled when closed limit is reached

### Task Structure

| Task | Priority | Function |
|------|----------|----------|
| Safety Task | 5 (Highest) | Monitors obstacle, limit switches; immediate safety reactions |
| Input Task | 4 | Debounces buttons (3 samples); queues button events |
| Gate Control Task | 3 | Processes button events; manages state machine |
| LED Control Task | 2 (Medium-Low) | Updates LED status based on gate state |

## Control Modes

### Manual Mode (Long Press ≥ 700ms)
- Driver/Security buttons work independently
- Gate stops on button release
- Best for parking attendant control

### Automatic Mode (Short Press < 700ms)
- Gate completes opening/closing cycle automatically
- Responds to obstacles and limit switches
- Best for frequent manual entry

## Control Logic

### Same-Panel Conflict Resolution
- If driver open + driver close held simultaneously → gate STOPS
- If security open + security close held simultaneously → gate STOPS

### Cross-Panel Priority
- **Security commands override driver commands**
- Security open + driver close → gate OPENS
- Security close + driver open → gate CLOSES

## Safety Features

### Obstacle Detection
1. Detects obstacle during closing
2. Automatically reverses for 500ms
3. Resumes closing when obstacle clears
4. Clears close flags to prevent re-closing

### Limit Switches
- Open limit stops gate opening automatically
- Closed limit stops gate closing automatically
- Monitored via dedicated binary semaphores for immediate response

## Synchronization

- **Gate Mutex** protects all shared state variables
- **Binary Semaphores** for immediate limit and obstacle reactions
- **Queue** for button event ordering and debouncing

## Configuration

```c
#define SHORT_PRESS_MS    700U   /* Auto/manual mode threshold (ms) */
#define DEBOUNCE_SAMPLES  3U     /* Button debounce stability count */
#define REVERSE_TIME_MS   500U   /* Obstacle reverse duration (ms) */
```

## Timing Constants

- **Button Debounce:** 10ms polling with 3-sample confirmation
- **Task Delays:** 20-10ms task cycle times for responsive control
- **Tick Rate:** Configurable via FreeRTOS (configTICK_RATE_HZ)
