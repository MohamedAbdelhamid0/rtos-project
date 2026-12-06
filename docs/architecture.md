# Architecture & Design Reference

This document details the software layering, real-time scheduling model, synchronization guarantees, and hardware register configuration of the Smart Parking Garage Gate Controller.

---

## 1. Software Layering

The firmware is split into three decoupled layers:

| Layer | Files | Responsibility |
| :--- | :--- | :--- |
| **Application & Tasks** | `src/main.c`, `src/app_tasks.c`, `include/app_tasks.h` | System bootstrap, task creation, periodic task loops, and LED state rendering |
| **Domain / RTOS Controller** | `src/gate_controller.c`, `include/gate_controller.h` | Encapsulated state machine, multi-panel conflict arbitration, mutex/semaphore/queue management |
| **Hardware Abstraction (HAL)** | `src/gpio_driver.c`, `include/gpio_driver.h`, `include/board_config.h` | Bare-metal TM4C123GH6PM GPIO register configuration and pin I/O |

Only `src/gpio_driver.c` includes `third_party/tm4c/tm4c123gh6pm.h`. Higher layers have no direct dependency on microcontroller register addresses, simplifying porting and unit testing.

---

## 2. Real-Time Scheduling & Priority Design

FreeRTOS runs with preemptive scheduling (`configUSE_PREEMPTION = 1`), time slicing enabled (`configUSE_TIME_SLICING = 1`), and a `1000 Hz` system tick (`1 ms` resolution).

### Priority Assignment Rationale

1. **`vSafetyTask` (Priority 5 — Highest)**
   - Guarantees obstacle detection and limit-switch stops preempt all other application activity.
   - Bypasses `button_queue` by polling `GPIO_ReadObstacle()` directly and consuming `open_limit_sem` / `close_limit_sem` binary semaphores.
2. **`vInputTask` (Priority 4 — High)**
   - Runs every `10 ms` to ensure deterministic button debouncing (`DEBOUNCE_SAMPLES = 3` -> `30 ms` confirmation time) and accurate short/long press duration measurement.
   - Signals `open_limit_sem` / `close_limit_sem` immediately when a limit switch debounces to pressed.
3. **`vGateControlTask` (Priority 3 — Medium)**
   - Drains all pending events from `button_queue` every `20 ms`, updates the state machine, and invokes `ApplyPriorityAndConflicts()`.
   - Intentionally ignores limit-switch and obstacle events because `vSafetyTask` owns safety transitions.
4. **`vLEDTask` (Priority 2 — Medium-Low)**
   - Visual feedback is soft real-time; running at `20 ms` (`50 Hz`) is imperceptible to human eyes while keeping CPU overhead negligible.

### Priority Inversion Protection

Shared mutable state (`gate_state`, `driver_*_held`, `security_*_held`, `reverse_start_tick`) is strictly private to `src/gate_controller.c` and guarded by `gate_mutex` (a FreeRTOS mutex created via `xSemaphoreCreateMutex()`). FreeRTOS mutexes automatically implement **priority inheritance**, preventing medium-priority tasks from blocking `vSafetyTask` if `vLEDTask` or `vGateControlTask` currently holds `gate_mutex`.

All critical sections inside `gate_controller.c` are short, non-blocking O(1) operations with no nested locks, making deadlock structurally impossible.

---

## 3. Complete State Transition Table

| Current State | Event / Condition | Next State | Notes |
| :--- | :--- | :--- | :--- |
| Any | Open button pressed (no conflicting close) | `OPENING` | Subject to panel arbitration |
| Any | Close button pressed (no conflicting open) | `CLOSING` | Subject to panel arbitration |
| `OPENING` | Open button released after `>= 700 ms` | `STOPPED_MIDWAY` | Manual hold mode |
| `OPENING` | Open button released after `< 700 ms` | `OPENING` | Auto one-touch mode continues |
| `CLOSING` | Close button released after `>= 700 ms` | `STOPPED_MIDWAY` | Manual hold mode |
| `CLOSING` | Close button released after `< 700 ms` | `CLOSING` | Auto one-touch mode continues |
| Any | Same-panel Open + Close held simultaneously | `STOPPED_MIDWAY` | Safe stop |
| Any | Security OPEN + Driver CLOSE held | `OPENING` | Security overrides Driver |
| Any | Security CLOSE + Driver OPEN held | `CLOSING` | Security overrides Driver |
| `CLOSING` | Obstacle detected (`PF4` active-low) | `REVERSING` | Clears `driver_close_held` & `security_close_held`; captures `reverse_start_tick` |
| `REVERSING` | `>= 500 ms` elapsed after obstacle clears | `STOPPED_MIDWAY` | Safe stop after reverse |
| `OPENING` or `REVERSING` | Open limit switch (`PD1`) triggered | `IDLE_OPEN` | Signaled via `open_limit_sem` |
| `CLOSING` | Closed limit switch (`PD2`) triggered | `IDLE_CLOSED` | Signaled via `close_limit_sem` |

---

## 4. FreeRTOS Kernel Configuration (`RTE/RTOS/FreeRTOSConfig.h`)

| Setting | Value | Rationale |
| :--- | :---: | :--- |
| `configTICK_RATE_HZ` | `1000` | `1 ms` tick granularity for debounce and press timing |
| `configTOTAL_HEAP_SIZE` | `8192` bytes | `Heap_4` coalescing allocator for tasks, queue, mutex, and semaphores |
| `configMINIMAL_STACK_SIZE` | `128` words | Default stack depth (`512` bytes on 32-bit Cortex-M4) |
| `configCHECK_FOR_STACK_OVERFLOW` | `2` | Method 2 pattern checking for early stack-overflow detection |
| `configASSERT(x)` | `__BKPT(0)` | Halts immediately in the debugger on kernel invariant violations |

---

## 5. Hardware Register Notes (`src/gpio_driver.c`)

- **Clock Gating:** Ports `B`, `D`, `E`, and `F` are enabled via `SYSCTL_RCGCGPIO_R`, followed by a readiness poll on `SYSCTL_PRGPIO_R` before touching any port register.
- **Locked Pins:** Both `PF0` (Port F) and `PD7` (Port D) are NMI-protected on TM4C123GH6PM; Ports F and D are unlocked with `0x4C4F434B` and committed via `GPIO_PORTx_CR_R` prior to configuration.
- **Electrical Biasing:**
  - `PF4` (LaunchPad on-board `SW1`) uses an internal **pull-up** (`GPIO_PORTF_PUR_R`) because `SW1` shorts `PF4` to `GND` when pressed (active-low).
  - External panel buttons and limit switches (`PE1`, `PB0`, `PB1`, `PD0`, `PD1`, `PD2`) use internal **pull-downs** (`GPIO_PORTx_PDR_R`) for active-high operation.
