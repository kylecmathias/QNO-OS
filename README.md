# QNO-OS

A lightweight FreeRTOS-based embedded OS for the **STM32U585** microcontroller on the **Arduino UNO Q**.

## Overview

Out of the box, the Arduino UNO Q runs Arduino sketches on top of a Zephyr RTOS layer on its onboard STM32U585 MCU. **QNO-OS** is an alternative firmware platform that replaces that stack with direct access to **FreeRTOS** and the **STM32U5 HAL**, paired with a thin **C++23** system and driver layer.

The goal is to keep the low-level control, transparency, and predictability of bare STM32 + FreeRTOS while still providing clean, high-level C++ abstractions for common peripherals and system services — plus a familiar `app_setup()` / `app_main()` user application entry point running as a statically allocated RTOS task.

## Architecture

QNO-OS is organized into three main layers:

* **Hardware & Boot (`Core/`, `Drivers/`)** — STM32CubeMX-generated MCU initialization, clocks (160 MHz), interrupts, and the STM32U5 HAL / CMSIS drivers. Boots the hardware and hands execution off to `qno_boot()`.
* **OS & Drivers (`QNO/`, `Middlewares/FreeRTOS-Kernel/`)** — FreeRTOS kernel (statically allocated core tasks and panic hooks) together with QNO's C++ system services and middle-level peripheral drivers.
* **User Space (`Inc/`, `Src/`)** — Application code written against QNO's C++ API, FreeRTOS, and STM32 HAL directly, running inside the user task via `app_setup()` and `app_main()`.

## Target Hardware

* **Board:** Arduino UNO Q (onboard MCU side)
* **MCU:** STMicroelectronics STM32U585 (ARM Cortex-M33 @ 160 MHz, FPU, 2 MB Flash, 784 KB SRAM)
* **Kernel:** FreeRTOS (ARM CM33 non-TrustZone port)
* **Language:** C11 (HAL / kernel) & C++23 (`-fno-exceptions -fno-rtti`)

## Status

Early work in progress — core boot, FreeRTOS integration, panic hooks, and timing primitives are underway, with additional C++ peripheral drivers planned.
