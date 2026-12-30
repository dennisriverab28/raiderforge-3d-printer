<p align="center">
  <img src="docs/banner.svg" alt="3D Printer Built From Scratch" width="100%">
</p>

<p align="center">
  <img src="https://img.shields.io/badge/STM32G0B1-03234B?logo=stmicroelectronics&logoColor=white" alt="STM32G0">
  <img src="https://img.shields.io/badge/C-A8B9CC?logo=c&logoColor=black" alt="C">
  <img src="https://img.shields.io/badge/FreeRTOS-2BA94A" alt="FreeRTOS">
  <img src="https://img.shields.io/badge/FATFS-555" alt="FATFS">
  <img src="https://img.shields.io/badge/CoreXY-7C3AED" alt="CoreXY">
  <img src="https://img.shields.io/badge/status-complete-22c55e" alt="Status">
</p>

<p align="center">
  Custom firmware for a <b>3D printer we designed, built and wired from scratch</b>. It runs on an STM32G0B1
  (Cortex-M0+) and handles CoreXY motion, PID temperature control and printing<br>
  G-code from an SD card. <b>No Marlin involved.</b>
</p>

<p align="center">
  <i>Senior Capstone Lab, Texas Tech University · Dennis Rivera · Quinton Cook · Matthew Garcia</i>
</p>

---

<p align="center">
  <img src="docs/photos/printing.jpg" alt="RaiderForge printing, with the nozzle at 207 of 210 C on its screen" width="48%">
  <img src="docs/photos/electronics.jpg" alt="The control board, power boards and stepper drivers on the back of the printer" width="48%">
</p>

## Results

- **It printed.** It printed from an SD card: calibration squares, calibration cubes and a Benchy-style boat.
- **Layers shifted to the right.** This showed up on the boat, the cubes and some of the squares, and we didn't solve it.
  Possible causes include belt tension, motor current, electrical noise and rounding in the code. The rounding is fixed here
  (each move used to drop the leftover fraction of a step), but the fix hasn't been tried on the printer.
- **Motion was calibrated by measurement:** 20,445 steps over 216 mm of travel, or 94.65 steps/mm (about 0.01 mm per step).

## How it works

```mermaid
flowchart LR
    SD[(SD card)] --> PARSE[G-code parser]
    PARSE --> MOT[Motion: CoreXY, Z, extruder]
    PARSE --> HOT[Hotend PID]
    PARSE --> BED[Bed PID]
    PARSE --> FAN[Part fan]
    TH[Thermistors] --> HOT
    TH --> BED
```

- **FreeRTOS:** 8 tasks connected by 6 queues, on a 16 MHz Cortex-M0+. The firmware uses about 91 KB of the 512 KB flash.
- **Motion:** timer interrupts count every step pulse, so each motor takes exactly the steps it was asked for.
  The two CoreXY motors share one timer and stay in sync when they need different step counts.
- **Temperature:** each heater runs a PID loop 10 times a second. Readings average 16 samples and reject outliers.
- **Heater safety:** a shorted sensor, an open sensor or an over-temperature reading turns the heater off.
- **Homing:** fast approach, back off, then a slow approach on each axis.

## Hardware

| Part | Detail |
|---|---|
| Controller | ST Nucleo-G0B1RE |
| Frame and motion | Aluminum extrusion, CoreXY belts, leadscrew Z, direct-drive extruder |
| Motors | 4 stepper drivers on their own board, to keep motor noise away from the rest of the electronics |
| Power | Buck converters for the lower-voltage supplies, MOSFET modules for the heaters and fans |
| Boards | Off-the-shelf modules, hand-soldered onto proto boards and wired into one system |
| Screen | 128x64 LCD with a rotary encoder |
| Storage | microSD |

<p align="center">
  <img src="docs/photos/wired.jpg" alt="The fully wired printer" width="60%">
</p>

## Team

| Who | Owned |
|---|---|
| **Dennis Rivera** (firmware lead) | Motion and kinematics, stepper driver, heater control, thermistors, debug tools, electronics, integration and testing |
| **Quinton Cook** | G-code parser, SD card, queues, semaphores and mutexes, and help integrating motion |
| **Matthew Garcia** | Display, mechanical design and 3D-printed mounts |

## Changes since the capstone

In December 2026 the code was reviewed again, and the bugs below were fixed and given tests.
**These fixes have been tested in simulation only, not on the printer.** The version we ran is in the
[earlier commits](../../commits/main).

- The hotend now accepts a new target at any time. Before, it read only one, so the end-of-print shutoff could be missed.
- A motion fault or failed homing now stops the motors and turns both heaters off. Before, it could stop the heater tasks from running.
- Leftover step fractions carry into the next move.
- Long, slow moves no longer trip the timeout.

## What is not finished

- **Acceleration:** the ramp code exists but isn't active, so moves start at full speed.
- **Display:** it worked in a separate build (see the photo) but is off by default here. `make DISPLAY=1` turns it on. That build compiles but hasn't been tested on the printer.
- **Travel limit switches:** the maximum-travel switches are wired but not checked while moving.
- **Temperature offset:** the integral term is capped at 18% power, so the hotend can settle a few degrees low.
- **`debug_build/`:** files from our separate hardware test build. They are kept for reference and don't compile with this version.

## Build

Needs the [Arm GNU toolchain](https://developer.arm.com/downloads/-/arm-gnu-toolchain-downloads), or import the project into STM32CubeIDE.

```bash
make          # firmware, in build/
make flash    # program the board over ST-Link
make test     # logic tests on your computer, no printer needed
```

## Files

```text
Core/Src/motion.c, stepper.c, homing.c    Motion
Core/Src/heater.c, bed_heater.c           Temperature control
Core/Src/thermistor.c, bed_thermistor.c   Sensor reading and filtering
Core/Src/parser.c, gcodefuncs.c, sdcard.c G-code and SD card
Core/Src/display.c                        Screen
Core/Src/main.c                           Setup and task creation
tests/                                    Logic tests
docs/                                     Diagrams and photos
```
