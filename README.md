# RP2350 FreeRTOS Motor Controller

A multitasking embedded control system built on **FreeRTOS** for the **Raspberry Pi Pico 2 W (RP2350, ARM Cortex-M33)**. An ultrasonic sensor measures distance, and the system responds in one of two ways: it dims or brightens an LED, or it drives a DC motor through an L298N H-bridge when an object comes close.

The project demonstrates core RTOS concepts on real hardware: task separation, priority-based preemptive scheduling, inter-task communication through a queue, hardware PWM, and fault-tolerant control.

> Final individual project for the *Microprocessor Engineering* course (2026), Ivan Franko National University of Lviv.
> Topic: *Project 16 — Multitasking Motor Control on FreeRTOS*.

![Hardware setup](docs/media/setup.jpg)

---

## Features

- **Three FreeRTOS tasks** with distinct priorities: sensor acquisition, PWM control, and serial diagnostics.
- **Queue-based communication** between the sensor and control tasks, with TX / RX / DROP counters that prove no data is lost.
- **Distance-proportional LED brightness** using 1 kHz hardware PWM.
- **Distance-proportional motor speed** through an L298N driver, with a minimum duty cycle that guarantees reliable motor start.
- **Hysteresis** on the mode-switch threshold, so noise near the threshold doesn't make the system flicker between modes.
- **Fault handling:** invalid sensor readings, echo timeouts, and a stalled data stream all drive the outputs to a safe state.
- **Periodic diagnostics** (1 Hz) sent to both hardware UART0 and USB CDC.

## Hardware

| Component | Role |
|---|---|
| Raspberry Pi Pico 2 W (RP2350) | Main microcontroller |
| HC-SR04 | Ultrasonic distance sensor |
| Blue LED + 100 Ω resistor | Primary-mode output |
| HW-093 module (L298N) | DC motor H-bridge driver |
| TT gear motor (3–6 V) | Secondary-mode actuator |
| XL4015 DC-DC buck converter | Regulates the battery pack to 5 V |
| 2 × 18650 Li-ion cells | Power for the motor driver |

### Pinout

| Pico 2 W | Pin | Connected to | Function |
|---|---|---|---|
| GP2 | 4 | HC-SR04 `Trig` | Output: 10 µs trigger pulse |
| GP3 | 5 | HC-SR04 `Echo` (via 1.2 kΩ / 2 kΩ divider) | Input: echo pulse width |
| GP15 | 20 | 100 Ω → LED anode | PWM: LED brightness |
| GP16 | 21 | L298N `ENA` | PWM: motor speed |
| GP17 | 22 | L298N `INA` | Digital: direction |
| GP18 | 24 | L298N `INB` | Digital: direction |
| GP0 / GP1 | 1 / 2 | Optional USB-UART adapter | UART0 TX / RX, 115200 8N1 |
| VBUS | 40 | HC-SR04 `VCC` | 5 V sensor supply from USB |
| GND | 18, 23, 38 | Common ground bus | Shared reference |

### Electrical notes

- **Echo level shifting.** The HC-SR04 outputs 5 V logic, but RP2350 GPIOs are 3.3 V. A resistive divider (1.2 kΩ / 2 kΩ) brings the signal down to about 3.1 V.
- **Common ground.** The battery pack, XL4015, L298N, and Pico share one ground. Without it, the control signals have no common reference.
- **Motor power.** The XL4015 output (5 V) feeds both `VCC` and `+5` on the L298N module. The motor never draws current from the Pico.
- **The `ENA` jumper is removed** so the Pico can control motor speed with PWM.

![Wiring](docs/media/wiring.jpg)

## Software architecture

```mermaid
flowchart LR
    S["Sensor task<br/>priority 3<br/>every 60 ms"] -- "SensorData_t<br/>(queue, depth 5)" --> C["PWM control task<br/>priority 2"]
    C -- "LED PWM" --> L[LED]
    C -- "ENA PWM, INA/INB" --> M[L298N + motor]
    C -- "shared status<br/>(critical section)" --> D["Diagnostics task<br/>priority 1<br/>every 1 s"]
    D --> U["UART0 + USB CDC"]
```

| Task | Priority | Period | Responsibility |
|---|---|---|---|
| `Sensor` | 3 (high) | 60 ms | Triggers the HC-SR04, measures the echo width, converts it to centimetres, and posts the result to the queue |
| `PWM_Ctrl` | 2 (medium) | Event-driven (blocks on the queue, 200 ms timeout) | Selects the operating mode and updates LED and motor outputs |
| `UART_Diag` | 1 (low) | 1 s | Prints a snapshot of the system state |

**Why these priorities:** The sensor task has the tightest timing, since echo measurement is time-critical, so it runs at the highest priority. The control task reacts as soon as new data arrives. Diagnostics are the least time-sensitive and must never delay control, so they run at the lowest priority.

**Data flow:** Measurements travel only through the FreeRTOS queue. The control task publishes a status snapshot for diagnostics inside a critical section, so the diagnostics task always reads a consistent state.

## Operating modes

| Mode | Condition | Behaviour |
|---|---|---|
| `MAIN_LED` | Distance ≥ 30 cm | Motor stopped. LED brightness changes linearly from 0 % at 100 cm to 100 % at 30 cm. |
| `EXTRA_MOTOR` | Distance < 30 cm | Motor runs forward (`INA=1`, `INB=0`). Duty cycle changes linearly from 30 % at 30 cm to 100 % at 3 cm. LED stays fully on to indicate motor mode. |
| `SAFE_ERROR` | Fault detected | Motor and LED switched off. |

**Hysteresis.** The system enters motor mode below 28 cm and returns to LED mode above 32 cm (30 cm ± 2 cm). Without this band, sensor noise at the threshold would toggle the mode several times per second.

**Minimum motor duty.** About 2 V drops across the L298N output stage, so a DC motor won't start at low duty cycles. The motor range therefore starts at 30 % instead of 0 %.

## Fault handling

| Fault | Detection | Response |
|---|---|---|
| Echo never arrives / stays high | 30 ms timeout in the measurement routine | Reading marked invalid |
| Out-of-range reading | Distance outside 3–400 cm | Reading marked invalid |
| Repeated invalid readings | 3 invalid readings in a row | `SAFE_ERROR`: all outputs off |
| Sensor task stalled | No queue message for 200 ms | `SAFE_ERROR`: all outputs off |
| Heap exhaustion / stack overflow | FreeRTOS hooks | System halts in a safe state |

A single bad reading is ignored and the outputs keep their last state. That prevents the motor from jerking on one spurious echo.

## Peripheral configuration

| Parameter | Value |
|---|---|
| System clock | 150 MHz |
| PWM clock divider | 150 → 1 MHz counter |
| PWM wrap | 999 → **1 kHz**, 1000 steps |
| LED PWM slice | Slice 7, channel B (GP15) |
| Motor PWM slice | Slice 0, channel A (GP16) |
| FreeRTOS tick | 1 kHz (1 ms) |
| Heap | 32 KB, `heap_4` |
| Queue | 5 × `SensorData_t` |
| UART0 | 115200 baud, 8N1, GP0 TX / GP1 RX |

## Building and flashing

**Requirements:** VS Code with the [Raspberry Pi Pico extension](https://marketplace.visualstudio.com/items?itemName=raspberry-pi.raspberry-pi-pico), which installs Pico SDK 2.3.1 and the ARM toolchain automatically.

1. Clone the repository:
   ```bash
   git clone https://github.com/artur4ik07/rp2350-freertos-motor-controller.git
   ```
2. Open the folder in VS Code. The extension detects the project (board: `pico2_w`).
3. Click **Compile** in the Pico extension panel.
4. Hold **BOOTSEL** on the board and connect it over USB. It mounts as a drive.
5. Copy `build/rp2350-freertos-motor-controller.uf2` to that drive. The board reboots and runs the firmware.

The FreeRTOS kernel (`RP2350_ARM_NTZ` port) is included in `FreeRTOS-Kernel/`, so no extra download is needed.

## Serial diagnostics

Open the serial port at **115200 8N1** in Tera Term, PuTTY, or the VS Code serial monitor. Output goes to both USB CDC and hardware UART0.

```text
[DIAG] TX=2241 RX=2241 DROP=0 in_q=0 | Msg #2241 | Dist:  58.6 cm (Thr 30+/-2) | Mode: MAIN_LED    | PWM:  59% | INA=0 INB=0
[DIAG] TX=2840 RX=2840 DROP=0 in_q=0 | Msg #2840 | Dist:  19.1 cm (Thr 30+/-2) | Mode: EXTRA_MOTOR | PWM:  58% | INA=1 INB=0
[DIAG] TX=3083 RX=3083 DROP=0 in_q=0 | Msg #3083 | Dist: ERR   | Mode: SAFE_ERROR  | PWM:   0% | INA=0 INB=0
```

| Field | Meaning |
|---|---|
| `TX` / `RX` | Messages sent to / received from the queue. Equal values mean no data was lost. |
| `DROP` | Messages rejected because the queue was full |
| `in_q` | Messages waiting in the queue at the moment of the snapshot |
| `Msg #` | Sequence number of the last processed measurement |
| `Mode`, `PWM`, `INA/INB` | Current mode, active duty cycle, and real direction pin states |

## Results

In testing, `TX` always equalled `RX` and `DROP` stayed at 0. The control task consumes every measurement before the next one arrives, so the queue never fills up.

The mode switch shows the hysteresis clearly. Moving closer, the system stays in `MAIN_LED` at 32.0 cm and switches to `EXTRA_MOTOR` at 27.0 cm. Moving back out, the motor keeps running at 31.0–31.5 cm (at the 30 % minimum duty), because the exit threshold is 32 cm. Once a reading passes 32 cm the system returns to `MAIN_LED` and stays there at 31.2 cm, since re-entering motor mode requires less than 28 cm. So at roughly the same distance the mode depends on the direction of approach.

Distance error against a ruler was within ±1.1 cm from 20 to 90 cm.

The full experiment, with measurements under three test conditions, is in the [project report](docs/Podfedko_RP2350_FreeRTOS.pdf).

## Known limitations

- **Sensor dead zone.** The HC-SR04 can't reliably measure below about 2–3 cm, because the transmitter is still ringing when a very close echo returns. Readings under 3 cm are treated as invalid.
- **Polling echo measurement.** The sensor task busy-waits on the echo pin (each wait is capped by a 30 ms timeout). That's acceptable at this scale, but a GPIO interrupt or PIO-based capture would free the CPU.
- **Sensor powered from VBUS.** The HC-SR04 only works while the Pico is connected over USB.
- **Single motor direction.** The design spins the motor forward only, since the task doesn't call for reversing.

## Repository structure

```text
.
├── rp2350-freertos-motor-controller.c   # Application firmware
├── FreeRTOSConfig.h                     # Kernel configuration
├── CMakeLists.txt                       # Build configuration
├── FreeRTOS_Kernel_import.cmake
├── pico_sdk_import.cmake
├── FreeRTOS-Kernel/                     # FreeRTOS kernel sources
├── docs/
│   ├── Podfedko_RP2350_FreeRTOS.pdf     # Full project report
│   └── media/                           # Hardware photos
└── .vscode/                             # VS Code / Pico extension settings
```

## Author

**Artur Podfedko**, group FEI-37s
Ivan Franko National University of Lviv
GitHub: [@artur4ik07](https://github.com/artur4ik07)
