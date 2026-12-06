# Smart Parking Garage Gate Controller (FreeRTOS / TM4C123G)

![MCU](https://img.shields.io/badge/MCU-TM4C123GH6PM-CC0000?style=flat-square)
![RTOS](https://img.shields.io/badge/RTOS-FreeRTOS%20(CMSIS--RTOS2)-007EC6?style=flat-square)
![Language](https://img.shields.io/badge/Language-C99-555555?style=flat-square)
![Toolchain](https://img.shields.io/badge/Toolchain-Keil%20MDK--ARM%20v5%20%2F%20ArmClang%206-0091BD?style=flat-square)
![License](https://img.shields.io/badge/License-MIT-green?style=flat-square)

A deterministic, real-time parking garage gate controller implemented in **C99** on the **Texas Instruments Tiva-C LaunchPad (TM4C123GH6PM)** using **FreeRTOS**. The firmware coordinates dual control panels (Driver & Security), automatic one-touch and manual hold modes, multi-panel conflict arbitration, software debouncing, limit-switch enforcement, and high-priority obstacle reversal.

---

## Key Features

- **Preemptive Multi-Tasking Architecture** — 4 dedicated FreeRTOS tasks separated by criticality (Safety > Input > Gate Control > LED Status).
- **Deterministic Safety Path** — Dedicated highest-priority `vSafetyTask` directly polls the obstacle sensor and reacts to limit-switch binary semaphores without waiting on the button queue.
- **Dual Operating Modes** — Automatic one-touch motion (`< 700 ms` tap) and manual dead-man hold (`>= 700 ms` hold, stops on release).
- **Multi-Panel Arbitration** — Same-panel conflicts halt the gate immediately (`STOPPED_MIDWAY`), while Security panel commands strictly override Driver panel commands.
- **Software Debouncing** — 3-sample consecutive stability filter at `10 ms` polling intervals (`30 ms` debounce window) with press-duration tracking.
- **Clean Layered Firmware** — Hardware register access is isolated in `gpio_driver`, state and mutex synchronization in `gate_controller`, and scheduling loops in `app_tasks`.

---

## System Architecture

```mermaid
flowchart LR
    HW["TM4C123GH6PM GPIO\n(Buttons, Limits, Obstacle, LEDs)"]

    subgraph HAL["Hardware Abstraction (gpio_driver)"]
        GPIO["GPIO_Read* / GPIO_LEDSet"]
    end

    subgraph Tasks["FreeRTOS Tasks"]
        T_IN["vInputTask\nPriority 4 | 10 ms"]
        T_SAFE["vSafetyTask\nPriority 5 | 10 ms"]
        T_CTRL["vGateControlTask\nPriority 3 | 20 ms"]
        T_LED["vLEDTask\nPriority 2 | 20 ms"]
    end

    subgraph IPC["Gate Controller (gate_controller)"]
        Q["button_queue\n(depth: 20)"]
        SEM["open_limit_sem\nclose_limit_sem"]
        MTX["gate_mutex +\nShared GateState"]
    end

    HW <--> GPIO
    GPIO --> T_IN
    GPIO -- "Direct Obstacle Poll" --> T_SAFE
    T_IN -- "Debounced Events" --> Q
    T_IN -- "Limit Press" --> SEM
    Q --> T_CTRL
    SEM --> T_SAFE
    T_SAFE <--> MTX
    T_CTRL <--> MTX
    MTX --> T_LED
    T_LED --> GPIO
```

### Gate State Machine

```mermaid
stateDiagram-v2
    [*] --> IDLE_CLOSED

    IDLE_CLOSED --> OPENING : Open button pressed
    OPENING --> IDLE_OPEN : Open limit switch
    OPENING --> STOPPED_MIDWAY : Long-press release / same-panel conflict
    OPENING --> CLOSING : Close command (or security override)

    IDLE_OPEN --> CLOSING : Close button pressed
    CLOSING --> IDLE_CLOSED : Closed limit switch
    CLOSING --> STOPPED_MIDWAY : Long-press release / same-panel conflict
    CLOSING --> OPENING : Open command (or security override)
    CLOSING --> REVERSING : Obstacle detected (clears close flags)

    REVERSING --> STOPPED_MIDWAY : 500 ms reverse timer elapsed
    REVERSING --> IDLE_OPEN : Open limit switch

    STOPPED_MIDWAY --> OPENING : Open button pressed
    STOPPED_MIDWAY --> CLOSING : Close button pressed
```

For full scheduling analysis, critical section boundaries, and state transition tables, see [docs/architecture.md](docs/architecture.md).

---

## Hardware Pinout (TM4C123GH6PM)

### Inputs

| Pin | Signal | Polarity | Internal Resistor | Description |
| :--- | :--- | :--- | :--- | :--- |
| **PE1** | Driver OPEN | Active-High | Pull-Down | Driver panel open button |
| **PB0** | Driver CLOSE | Active-High | Pull-Down | Driver panel close button |
| **PB1** | Security OPEN | Active-High | Pull-Down | Security panel open button |
| **PD0** | Security CLOSE | Active-High | Pull-Down | Security panel close button |
| **PD1** | Open Limit Switch | Active-High | Pull-Down | Triggered when gate reaches fully open position |
| **PD2** | Closed Limit Switch | Active-High | Pull-Down | Triggered when gate reaches fully closed position |
| **PF4** | Obstacle / SW1 | Active-Low | Pull-Up | On-board LaunchPad `SW1`; triggers safety reversal |

### Status Outputs (On-Board RGB LED)

| Pin | Color | Active Gate States |
| :--- | :--- | :--- |
| **PF3** | Green | `OPENING`, `REVERSING` |
| **PF1** | Red | `CLOSING` |
| *(Off)* | None | `IDLE_CLOSED`, `IDLE_OPEN`, `STOPPED_MIDWAY` |

---

## RTOS Tasks & Synchronization

### Task Table

| Task | Priority | Stack (words) | Period | Responsibility |
| :--- | :---: | :---: | :---: | :--- |
| `vSafetyTask` | **5** *(Highest)* | 128 | 10 ms | Direct obstacle polling, `500 ms` reverse timeout, limit-switch enforcement |
| `vInputTask` | **4** *(High)* | 128 | 10 ms | 3-sample button debouncing, press duration timing, limit semaphore signaling |
| `vGateControlTask` | **3** *(Medium)* | 256 | 20 ms | Event queue processing, manual/auto mode transitions, panel conflict arbitration |
| `vLEDTask` | **2** *(Medium-Low)* | 128 | 20 ms | Mutex-protected state polling and status LED indication |

### Synchronization Primitives

| Primitive | Type | Purpose |
| :--- | :--- | :--- |
| `gate_mutex` | Mutex | Serializes access to `gate_state`, held-button flags, and `reverse_start_tick` |
| `button_queue` | Queue (20 items) | Decouples debounced input capture from state-machine processing |
| `open_limit_sem` | Binary Semaphore | Immediate wake/signal from `vInputTask` to `vSafetyTask` on open-limit contact |
| `close_limit_sem` | Binary Semaphore | Immediate wake/signal from `vInputTask` to `vSafetyTask` on closed-limit contact |

---

## Control & Safety Logic

### Operating Modes

- **Automatic Mode (Short Tap `< 700 ms`):** Pressing and quickly releasing an Open/Close button latches motion until a limit switch, obstacle, or opposing command occurs.
- **Manual Mode (Long Hold `>= 700 ms`):** Holding a button moves the gate while held and stops it (`STOPPED_MIDWAY`) upon release.

### Multi-Panel Priority Matrix

| Simultaneous Inputs | Resulting Gate State | Rule |
| :--- | :--- | :--- |
| Driver OPEN + Driver CLOSE | `STOPPED_MIDWAY` | Same-panel conflict -> safe stop |
| Security OPEN + Security CLOSE | `STOPPED_MIDWAY` | Same-panel conflict -> safe stop |
| Security OPEN + Driver CLOSE | `OPENING` | Security panel overrides Driver |
| Security CLOSE + Driver OPEN | `CLOSING` | Security panel overrides Driver |

### Obstacle Safety Sequence

1. `vSafetyTask` directly samples `PF4` (`GPIO_ReadObstacle()`) every `10 ms`.
2. If an obstacle is detected while `gate_state == CLOSING`:
   - Both `driver_close_held` and `security_close_held` flags are cleared so held close buttons cannot immediately re-assert `CLOSING`.
   - Gate transitions to `REVERSING` (Green LED on) and records `reverse_start_tick`.
3. `vSafetyTask` waits until the obstacle clears.
4. Once `REVERSE_TIME_MS` (`500 ms`) elapses, the gate stops safely in `STOPPED_MIDWAY` (or transitions to `IDLE_OPEN` if the open limit switch is reached first).

---

## Project Structure

```text
.
├── smart_gate_rtos.uvprojx       # Keil uVision 5 project (Target: TM4C123GH6PM)
├── docs/
│   └── architecture.md           # Detailed RTOS, state machine & hardware reference
├── include/
│   ├── board_config.h            # Pin definitions, timing constants & RTOS parameters
│   ├── gpio_driver.h             # Hardware abstraction interface
│   ├── gate_controller.h         # State machine & synchronization API
│   └── app_tasks.h               # FreeRTOS task prototypes & creation helper
├── src/
│   ├── main.c                    # Initialization and FreeRTOS scheduler entry point
│   ├── gpio_driver.c             # TM4C123GH6PM bare-metal GPIO driver
│   ├── gate_controller.c         # Mutex-protected state machine & conflict resolver
│   └── app_tasks.c               # Input, Safety, Gate Control, and LED tasks
├── third_party/
│   └── tm4c/
│       └── tm4c123gh6pm.h        # TI TM4C123GH6PM memory-mapped register definitions
└── RTE/
    ├── Device/TM4C123GH6PM/      # CMSIS startup assembly and system clock setup
    ├── RTOS/FreeRTOSConfig.h     # FreeRTOS kernel configuration (1000 Hz, Heap_4)
    └── _TM4C123GH6PM/            # Keil RTE component definitions
```

---

## Getting Started

### Prerequisites

- **Keil MDK-ARM (uVision 5)** with **Arm Compiler 6 (ArmClang)**
- Required CMSIS Software Packs (install via Keil Pack Installer):
  - `ARM::CMSIS` (`6.3.0`)
  - `ARM::CMSIS-FreeRTOS` (`11.2.0`)
  - `Keil::TM4C_DFP` (`1.1.0`)
  - `Keil::ARM_Compiler` (`1.7.2`)
- **Hardware (optional):** TI EK-TM4C123GXL LaunchPad + pushbuttons/switches wired per the pinout table (or run in the Keil uVision simulator).

### Build & Flash

1. Clone the repository:
   ```bash
   git clone https://github.com/MohamedAbdelhamid0/tm4c123-freertos-smart-gate.git
   ```
2. Open `smart_gate_rtos.uvprojx` in **Keil uVision 5**.
3. Ensure target **`TM4C123GH6PM`** is selected and press **F7** (Build) to compile.
4. Connect the Tiva-C LaunchPad (or select the uVision Simulator under *Options for Target -> Debug*) and press **F8** (Download) or **Ctrl+F5** (Start Debug Session).

---

## Configuration

All tunable timing, debounce, stack, and priority parameters live in [`include/board_config.h`](include/board_config.h):

| Macro | Default | Description |
| :--- | :---: | :--- |
| `SHORT_PRESS_MS` | `700U` | Threshold separating auto one-touch (`<`) and manual hold (`>=`) |
| `DEBOUNCE_SAMPLES` | `3U` | Consecutive identical reads required for a stable edge (`30 ms` @ `10 ms` poll) |
| `REVERSE_TIME_MS` | `500U` | Duration of safety reversal upon obstacle detection |
| `BUTTON_QUEUE_LENGTH` | `20U` | Maximum buffered debounced button events |

---

## License

This project is licensed under the MIT License — see the [LICENSE](LICENSE) file for details.
