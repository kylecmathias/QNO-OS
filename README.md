# QNO-OS

A lightweight **FreeRTOS** embedded OS and dual-processor IPC stack for the **STM32U585** microcontroller on the **Arduino UNO Q**. Tested and verified on live hardware.

## Overview

Out of the box, the Arduino UNO Q runs Arduino sketches on top of a Zephyr RTOS layer on its onboard STM32U585 MCU (ARM Cortex-M33 @ 160 MHz, FPU, 2 MB Dual-Bank Flash, 784 KB SRAM). **QNO-OS** is an alternative firmware platform that replaces that stack with direct access to **FreeRTOS** and the **STM32U5 HAL**, paired with a thin, statically allocated **C++23** (`-fno-exceptions -fno-rtti`) system and driver layer.

The goal is to keep the low-level control, transparency, and predictability of bare STM32 + FreeRTOS while providing clean, high-level C++ abstractions for peripherals, fault diagnostics, and inter-processor communication — plus a familiar `app_setup()` / `app_main()` entry point running inside a statically allocated RTOS task.

On the MCU↔MPU side, QNO-OS reimplements the stock `arduino-router` MessagePack-RPC stack from scratch over `LPUART1` (**`QNO::Bridge`**, including virtual console stdio over TCP port `7500`), and introduces **`QNO::Rail`** — a custom zero-copy binary IPC and O(1) vector-table RPC protocol over the UNO Q's unused internal **12 MHz `SPI3`** lines (`/dev/spidev0.0`), complete with a native ARM64 Linux `systemd` daemon (`qno-raild`), C/C++ shared library (`libqnorail.so`), and Python 3 package (`qno_rail`).

---

## The Core Problem

Developing deterministic, high-throughput firmware on the UNO Q's stock software stack runs into four practical bottlenecks:

1. **Layered RTOS Overhead:** Zephyr abstractions sit between user code and the STM32U585, obscuring direct FreeRTOS scheduling, static memory budgets, interrupt priorities, and hardware coprocessors (GPDMA1, CORDIC, FMAC, AES, HASH, TRNG).
2. **Slow Serial-Only RPC:** Stock MCU↔MPU communication funnels everything through MessagePack-RPC over 115200-baud UART (`LPUART1`), capping round-trip latency (~5.5 ms) and bulk binary throughput.
3. **Unused High-Speed Interconnect:** The UNO Q wires an internal SPI bus (`/dev/spidev0.0` ↔ STM32 `SPI3`) directly between the Qualcomm Linux MPU and STM32U585, which sits idle unless driven by a dedicated DMA transport and Linux multiplexer.
4. **Silent Hardware Faults & Blind Iteration:** Bare-metal firmware that hangs in `while (1)` on faults or lacks host-side unit tests slows down debugging and makes regressions easy to miss.

**QNO-OS** addresses all four with direct FreeRTOS + HAL control, full **GPDMA1** serial/bus drivers (`SPI`, `I2C`, `UART`, `FDCAN`, `SAI`, `PSSI`), zero-heap RAII **`QNO::Task`** wrappers, drop-in `QNO::Bridge` compatibility, the 12 MHz `QNO::Rail` SPI3 stack, Cortex-M33 register crash dumps, and a two-tier host + on-target verification suite (**5,993 total assertions**).

---

## Architecture

```text
+-------------------------------------------------------------------+
|                 Qualcomm ARM64 Linux MPU (UNO Q)                  |
|                                                                   |
|  User Python / C++ Apps                                           |
|    ├── qno_rail (Python ctypes) / libqnorail.so (C++23 / C ABI)   |
|    │       └── Unix Socket (/run/qno-rail/rail.sock)              |
|    │               └── qno-raild (C++23 systemd daemon)           |
|    │                       └── /dev/spidev0.0 (12 MHz SPI)        |
|    └── arduino-router (stock service)                             |
|            ├── Unix Socket (/var/run/arduino-router.sock)         |
|            ├── Virtual Monitor TCP (127.0.0.1:7500)               |
|            └── /dev/ttyHS1 (115200 baud, RTS/CTS)                 |
+----------------------------+----------------------+---------------+
                             |                      |
             12 MHz SPI3     |                      |  LPUART1 (115200)
          (GPDMA1 Ch2/Ch3)   |                      |  (MsgPack-RPC + stdio)
                             v                      v
+-------------------------------------------------------------------+
|              STM32U585 MCU (Cortex-M33 @ 160 MHz)                 |
|                                                                   |
|  User Space (Src/qno_main.cpp: app_setup() / app_main())          |
|  ---------------------------------------------------------------  |
|  QNO C++23 System & Driver Layer (QNO/Inc, QNO/Src)               |
|   ├── IPC/RPC: QNO::Rail (SPI3 DMA) | QNO::Bridge + QNO::MsgPack  |
|   ├── Buses  : QNO::SPI | QNO::I2C | QNO::UART | QNO::CAN         |
|   ├── Stream : QNO::SAI (Circular DMA) | QNO::Pssi (8-bit Parallel)|
|   ├── Periph : QNO::GPIO | QNO::Signal (ADC/DAC/CORDIC/PWM)       |
|   ├── Visual : QNO::LED (TIM5/TIM8 RGB + TIM16 8x13 BAM Matrix)   |
|   └── Core   : QNO::Task | QNO::Lock | QNO::Time | QNO::Sys | Log |
|  ---------------------------------------------------------------  |
|  FreeRTOS Kernel (ARM CM33 NTZ, static allocation, heap_4)        |
|  STM32U5xx HAL + CMSIS + CubeMX Init (Core/, Drivers/)            |
+-------------------------------------------------------------------+
```

---

## Repository Structure

```text
QNO-OS/
├── QNO/
│   ├── Inc/                        # Public C++23 OS & driver headers (qno_*.hpp, FreeRTOSConfig.h)
│   └── Src/                        # Driver implementations, FreeRTOS hooks, Cortex-M33 fault dumps
├── Linux/
│   ├── protocol/                   # Shared 8-byte SPI wire header, CRC-16, and Unix IPC protocol
│   ├── qno-raild/                  # C++23 systemd daemon owning /dev/spidev0.0
│   ├── qno-rail/                   # libqnorail.so (C++23 / C ABI) + Python 3 qno_rail package
│   ├── Makefile                    # Native aarch64 build
│   ├── install.sh                  # Installs daemon, systemd unit, libqnorail.so, and Python pkg
│   └── deploy.ps1                  # One-command SSH upload, remote build, and service restart
├── Src/
│   └── qno_main.cpp                # User application entry points: app_setup() & app_main()
├── Inc/                            # User application headers
├── Core/                           # STM32CubeMX clocks (160 MHz), pin mux, HAL peripheral init
├── Drivers/                        # STM32U5xx HAL & CMSIS
├── Middlewares/FreeRTOS-Kernel/    # FreeRTOS kernel (CM33 non-TrustZone port)
├── Tests/
│   ├── Unit/                       # Host-side doctest unit tests (16 suites) + STM32/RTOS fakes
│   └── Hardware/                   # On-target UNO Q verification suite (1,708 cases) + Linux peers
├── CMakeLists.txt                  # Firmware build (supports Src/ user app or QNO_HW_TESTS=ON)
├── CMakePresets.json               # Debug, Release, and HwTests presets (arm-none-eabi + Ninja)
├── flash.ps1                       # Build, OpenOCD SWD flash over SSH, and live serial monitor
└── test.ps1                        # Unified runner for host unit tests and on-target HW tests
```

---

## Under the Hood

### `QNO::Rail` — 12 MHz SPI3 Binary IPC & O(1) Vector-Table RPC
Designed as a low-latency, high-throughput companion to `QNO::Bridge`:
* **Zero-Copy GPDMA1 Ring:** The STM32 runs `SPI3` in slave mode backed by a 16-slot circular DMA TX/RX ring (`GPDMA1` Ch2 RX / Ch3 TX). `HAL_SPI_TxRxCpltCallback` performs a sub-microsecond pointer swap and immediately re-arms the next transfer.
* **Compact Wire Protocol:** Every SPI slot (`QNO_RAIL_SLOT_SIZE`, default `256 B`, power-of-2 from `32 B` to `512 B`) carries an 8-byte packed header (`magic = 0x524C`, `id`, `flags`, `seq`, `length`), up to `246 B` of payload, and a **CRC-16-CCITT** (`0x1021`, init `0xFFFF`) trailer. Payloads larger than one slot automatically fragment across `FLAG_FIRST` / `FLAG_MORE` / `FLAG_LAST` chunks and reassemble transparently on both sides.
* **Two Clean Planes:**
  * **Data Plane:** Arbitrary packed structs (`RAILDATA`), strings, or multi-KB binary blobs routed by 16-bit logical `pid` via one-shot calls (`notify`, `transmit`, `respond`) or stateful RAII `Rail::Endpoint`s (`poll`, `wait`).
  * **RPC Plane:** O(1) 64-slot function vector table indexed by `fn_id` (`0..63`) instead of string lookups. Supports `DispatchMode::IMMEDIATE` (runs on the Rail worker task) and `DispatchMode::DEFERRED` (queued for user-task execution via `dispatch()` / `dispatchAll()`), plus fire-and-forget `trigger()`, blocking `call()`, and pipelined non-blocking `callAsync()` / `collect()` / `cancel()`.
* **Linux Companion (`Linux/`):** `qno-raild` runs as a boot-enabled `systemd` service (~320 KB RSS) that clocks `/dev/spidev0.0` at 12 MHz with adaptive burst/idle polling and multiplexes any number of C++ or Python processes over `/run/qno-rail/rail.sock` with automatic client-disconnect cleanup.

### `QNO::Bridge` & Virtual Console (`LPUART1` ↔ `arduino-router`)
* Full MessagePack-RPC client/server (`QNO::MsgPack` + `QNO::Bridge`) speaking natively to the UNO Q's stock `arduino-router` service over `LPUART1` (115200 baud, hardware RTS/CTS).
* Supports `provide()` / `unprovide()` / `call()` / `notify()` with variadic C++23 template packing/unpacking (automatically coercing Python `float64` ↔ MCU `float32`, ints, bools, strings, and raw binary).
* **Seamless `printf` Console:** With `QNO_STDIO_BRIDGE_MONITOR = 1`, `_write`/`_read` route line-buffered `printf()`, `QNO::Logging`, and `stdin` over Bridge `mon/write` & `mon/read` notifications so you can stream live console output via `arduino-router` TCP port `7500` **without stopping `arduino-router`**. Fatal panics bypass FreeRTOS and dump raw polled UART bytes directly.

### `QNO::Signal` & `QNO::LED`
* **Analog & Waveforms:** 14-bit `ADC1` reads (`0..16383`), 12-bit `DAC1` outputs (`0..4095`), hardware `TIM1`/`TIM3`/`TIM4` PWM with automatic sibling-channel CCR rescaling when frequency changes on a shared timer, and continuous DMA waveform synthesis (`SINE`, `SQUARE`, `TRIANGLE`, `SAWTOOTH`, `IMPULSE`) using the **CORDIC** coprocessor + `TIM7` + `GPDMA1` → `DAC1`.
* **Onboard LEDs & 8×13 Matrix:** `TIM5` (LED3) and `TIM8` complementary channels (LED4) drive RGB PWM; `TIM16` scans the Charlieplexed 8×13 LED matrix at ~6.7 kHz using double-buffered 5-bit Binary Angle Modulation (BAM) while preserving upper `GPIOF` (`PF11..PF15`) pin states.

### External Bus Drivers & Complete 16-Channel `GPDMA1` Map
All six STM32U585 external communication buses (`SPI2`, `I2C2`/`I2C4`, `USART1`, `FDCAN1`, `SAI1`, and `PSSI`) have thread-safe C++23 drivers backed by hardware DMA and ISR-releasable binary semaphore bus locks:
* **Auto-DMA Yielding + Non-Blocking Async:** Blocking transfers in `QNO::SPI`, `QNO::I2C`, `QNO::UART`, and `QNO::Pssi` automatically use fast polling for tiny payloads and transparently switch to `GPDMA1` (yielding the CPU to other FreeRTOS tasks until completion ISR) for larger buffers — alongside explicit `*Async()` non-blocking APIs with completion callbacks.
* **Background DMA+IDLE & Circular Audio:** `QNO::UART` continuously feeds a 512 B lock-free RX ring via `GPDMA1` + IDLE-line interrupts, while `QNO::SAI` links a circular `GPDMA1` linked-list queue for zero-copy double-buffered half/full ping-pong capture.
* **Bosch `FDCAN1` (80 MHz `PLL1Q`):** Dedicated hardware Message RAM (no DMA channel needed) with exact zero-error bit timings for Classic CAN (`125k`–`1M`) and CAN-FD with BRS (`1M`–`5M` data phase, up to 64 B payloads), 28 standard + 8 extended hardware filters, and ISR-fed RX ring.

| GPDMA1 Channels | Peripheral | QNO Driver | Transfer Mode |
| :--- | :--- | :--- | :--- |
| **Ch0 / Ch1** | `LPUART1` RX / TX | `QNO::Bridge` | Standard (`DMA_NORMAL`) |
| **Ch2 / Ch3** | `SPI3` RX / TX | `QNO::Rail` | Zero-copy 16-slot ring |
| **Ch4 / Ch5** | `DAC1` Ch1 / Ch2 | `QNO::Signal` | Circular Linked-List (TIM7) |
| **Ch6 / Ch7** | `SPI2` RX / TX | `QNO::SPI` | Auto-DMA (`> 16 B`) & Async |
| **Ch8 / Ch9** | `USART1` RX / TX | `QNO::UART` | DMA+IDLE RX Ring & Async TX |
| **Ch10 / Ch11** | `I2C2` RX / TX | `QNO::I2C` (`BUS2`) | Auto-DMA (`> 8 B`) & Async |
| **Ch12 / Ch13** | `I2C4` RX / TX | `QNO::I2C` (`BUS4`) | Auto-DMA (`> 8 B`) & Async |
| **Ch14** | `SAI1_Block_A` RX | `QNO::SAI` | Circular Linked-List Ping-Pong |
| **Ch15** | `DCMI_PSSI` RX / TX | `QNO::Pssi` | Dynamic Half-Duplex Word DMA |

### `QNO::Task` — Zero-Heap Static RAII FreeRTOS Tasks
* `QNO::Task<StackBytes>` embeds `StaticTask_t` and `StackType_t[]` directly inside the object (**0 B heap usage**, compile-time `static_assert` on stack size/alignment) with all implementation shared in a non-templated base to avoid Flash bloat.
* An internal trampoline lets task functions simply `return` (no manual `vTaskDelete(nullptr)`), signals `join()`, and parks via `vTaskSuspend(nullptr)` so `join()` / `stop()` / `start()` / `~Task()` synchronously delete the TCB — making rapid restarts and stack-scoped RAII destruction completely deterministic without waiting on the FreeRTOS Idle task.
* Cooperative cancellation via `QNO::ThisTask::shouldStop()` ensures tasks release any held `QNO::Mutex` cleanly before exiting, with an automatic timeout fallback for uncooperative loops.

### `QNO::Sys`, Fault Diagnostics & Runtime Guards
* Naked Cortex-M33 assembly fault handlers (`HardFault`, `BusFault`, `UsageFault`, `MemManage`) unwind `MSP`/`PSP` and dump stacked `R0–R3, R12, LR, PC, xPSR` plus `CFSR, HFSR, DFSR, MMFAR, BFAR` over polled UART instead of silently spinning.
* `SCB->CCR` enables `DIV_0_TRP` (hardware divide-by-zero trapping).
* Static compile-time checks (`static_assert` / C++23 `concepts`) plus toggleable `RUNTIME_CHECKS` guards (`QNO_CHECK_WARN`, `QNO_CHECK_CRITICAL`, `QNO_CHECK_FATAL`) protect driver entry points and ISR context boundaries.

---

## Usage

### 1. MCU User Application (`Src/qno_main.cpp`)
`Core/Src/main.c` initializes clocks and HAL peripherals, then hands off to `qno_boot()`, which initializes all `QNO::*` drivers and launches the statically allocated user task running `app_setup()` once and `app_main()` in a loop.

```cpp
#include "qno_main.hpp"

#include <cstdio>
#include "FreeRTOS.h"
#include "task.h"

#include "qno_bridge.hpp"
#include "qno_leds.hpp"
#include "qno_rail.hpp"
#include "qno_signal.hpp"
#include "qno_time.hpp"

// Packed binary structs shared with Linux over 12 MHz SPI3 Rail
RAILDATA SensorFrame {
    uint32_t timestamp_ms;
    uint16_t adc_raw;
    uint8_t status;
};

RAILDATA ScaleArgs {
    float value;
    float gain;
};

static constexpr uint16_t PID_TELEMETRY = 10U;
static constexpr uint16_t FN_SCALE_ON_LINUX = 1U;
static constexpr uint16_t MCU_FN_READ_ADC = 10U;

static uint32_t handleReadAdc() {
    return QNO::Signal::analogIn(QNO::Pins::A2);
}

void app_setup() {
    QNO::Signal::initIn(QNO::Pins::A2);
    QNO::Rail::init();

    // Expose an O(1) SPI3 Rail RPC callable from Linux Python/C++
    QNO::Rail::bind(MCU_FN_READ_ADC, handleReadAdc);

    // Expose a MsgPack-RPC over LPUART1 arduino-router
    QNO::Bridge::provide("mcu/add", [](int32_t a, int32_t b) -> int32_t {
        return a + b;
    });

    // Status LED green
    QNO::LED::updateRGBLED(QNO::LED::RGBLED::LED3, { .R = 0, .G = 80, .B = 0 });
    std::printf("QNO-OS user app ready.\r\n");
}

void app_main() {
    // Stream a binary telemetry struct to Linux over SPI3
    SensorFrame frame {
        .timestamp_ms = static_cast<uint32_t>(QNO::Time::millis()),
        .adc_raw = QNO::Signal::analogIn(QNO::Pins::A2),
        .status = 1U
    };
    QNO::Rail::notify(frame, PID_TELEMETRY);

    // Blocking RPC into Linux over SPI3 (~1.8 ms RTT)
    float scaled = 0.0f;
    if (QNO::Rail::call(FN_SCALE_ON_LINUX, ScaleArgs{ .value = static_cast<float>(frame.adc_raw), .gain = 0.5f }, scaled)) {
        std::printf("Scaled ADC = %d\r\n", static_cast<int>(scaled));
    }

    vTaskDelay(pdMS_TO_TICKS(100));
}
```

### 2. Linux MPU Companion (`Python 3` via `qno_rail`)
Once `Linux/deploy.ps1` has installed `qno-raild`, `libqnorail.so`, and the `qno_rail` Python package on the UNO Q:

```python
import ctypes
from qno_rail import RailClient

class SensorFrame(ctypes.Structure):
    _pack_ = 1
    _fields_ = [("timestamp_ms", ctypes.c_uint32), ("adc_raw", ctypes.c_uint16), ("status", ctypes.c_uint8)]

class ScaleArgs(ctypes.Structure):
    _pack_ = 1
    _fields_ = [("value", ctypes.c_float), ("gain", ctypes.c_float)]

rail = RailClient()
ep = rail.endpoint(10)

# Bind fn_id 1 so the STM32 can call into Python
rail.bind(1, lambda a: ctypes.c_float(a.value * a.gain), arg_cls=ScaleArgs)

# Call MCU fn_id 10 (live 14-bit STM32 ADC1 read over 12 MHz SPI3)
adc = rail.call(10, ret_cls=ctypes.c_uint32)
print("Live STM32 ADC1 A2:", adc.value)

# Wait for a binary SensorFrame pushed by the STM32
pkt = ep.wait(timeout_ms=1000, struct_cls=SensorFrame)
if pkt:
    print(f"t={pkt.timestamp_ms} ms, raw={pkt.adc_raw}")

ep.close()
rail.close()
```

Native C++23 clients on Linux can link directly against `-lqnorail` using [`Linux/qno-rail/include/qno_rail.hpp`](Linux/qno-rail/include/qno_rail.hpp) (or the pure C ABI in [`qno_rail_c.h`](Linux/qno-rail/include/qno_rail_c.h)).

---

## API Reference

All `QNO::*` module `init()` routines (except `QNO::Rail::init()`) are invoked automatically during `qno_boot()` before `app_setup()` starts. Click any module below to expand its full API:

<details>
<summary><strong><code>QNO::Rail</code></strong> — 12 MHz SPI3 binary IPC &amp; O(1) vector-table RPC (<code>qno_rail.hpp</code>)</summary>

Source: [`QNO/Inc/qno_rail.hpp`](QNO/Inc/qno_rail.hpp)

* **Macros & Concepts:**
  * **`RAILDATA`**: Expands to `struct [[gnu::packed]]` so user payload structs have deterministic, padding-free wire layout across STM32 and ARM64 Linux.
  * **`RailPayload<T>`**: C++23 concept constraining typed send/receive payloads to trivially copyable scalars or packed structs that fit inside one SPI slot (`<= MAX_PAYLOAD_SIZE`, excluding pointers, C arrays, and view types).
* **Types & Diagnostics:**
  * **`DispatchMode`**: Controls where incoming MPU→MCU RPC handlers run — `IMMEDIATE` executes directly on the `qno_rail` worker task; `DEFERRED` queues the call until user code calls `dispatch()` / `dispatchAll()`.
  * **`RxMeta`**: Metadata populated on received Data Plane frames (`flags`, `seq`).
  * **`CallToken`**: Non-blocking handle returned by `callAsync()` (`slot`, `seq`, `fn_id`, `valid()`).
  * **`Stats`**: Hardware/protocol counters (`tx_frames`, `rx_frames`, `crc_errors`, `length_errors`, `tx_drops`, `rx_drops`, `spi_errors`, `rpc_calls`, `rpc_errors`).
* **Bus Control:**
  * **`init()`**: Starts the `SPI3` GPDMA1 16-slot TX/RX ring and launches the `qno_rail` worker task.
  * **`processRx()`**: Manually drains the DMA RX ring (used internally by the worker task and host unit tests).
  * **`crc16(data)`**: Computes CRC-16-CCITT (`0x1021`, init `0xFFFF`) over a byte span.
  * **`getStats()` / `resetStats()`**: Reads or zeroes the live `Stats` counters.
* **Data Plane (One-Shot):**
  * **`notify(data, pid)`**: Fire-and-forget transmission of a `RailPayload`, `std::string_view`, or arbitrary byte span (automatically multi-chunked if `> MAX_PAYLOAD_SIZE`) to logical destination `pid`.
  * **`transmit(req, res, pid, timeout_ms)` / `transmitRaw(...)`**: Sends a request on `pid` with `FLAG_REQUEST` and blocks until the remote peer replies with a matching `seq` or `timeout_ms` expires.
  * **`respond(pid, req_seq, reply)`**: Sends a `FLAG_RESPONSE` reply back to a peer's `transmit()` request using its sequence number (`RxMeta::seq`).
* **`Rail::Endpoint` (Stateful RX/TX Channel):**
  * **`open(pid)` / `close()` / `isOpen()` / `pid()`**: Subscribes or unsubscribes this endpoint's internal RX queue to incoming frames matching `pid`.
  * **`notify(...)` / `transmit(...)` / `respond(req_seq, ...)`**: Convenience wrappers bound to this endpoint's `pid`.
  * **`poll(out, [meta])`**: Non-blocking pop of the oldest queued struct, string, or raw bytes; returns `false` immediately if empty.
  * **`wait(out, timeout_ms, [meta])`**: Blocks up to `timeout_ms` (default `WAIT_FOREVER`) until a message arrives on this endpoint.
  * **`clear()`**: Discards all currently queued frames in this endpoint.
* **RPC Plane (O(1) Vector Table, `fn_id` `0..MAX_RPC_FUNCS-1`):**
  * **`bind(fn_id, fn, mode)` / `bindRaw(fn_id, handler, ctx, mode)`**: Registers a free function, captureless lambda, or raw byte handler at vtable index `fn_id`.
  * **`unbind(fn_id)`**: Removes the handler at `fn_id` (subsequent remote calls return `FLAG_ERROR`).
  * **`dispatch()` / `dispatchAll()`**: Executes one or all queued `DEFERRED` incoming RPC calls on the calling user task and sends their replies.
  * **`trigger(fn_id, [arg])` / `triggerRaw(...)`**: Fire-and-forget MCU→MPU RPC invocation with no reply wait.
  * **`call(fn_id, [arg], out_ret, timeout_ms)` / `callVoid(...)` / `callRaw(...)`**: Blocking MCU→MPU RPC returning `true` if the remote call succeeded and populated `out_ret`.
  * **`callAsync(fn_id, [arg])` / `collect(token, out_ret)` / `cancel(token)`**: Pipelined non-blocking RPC — launch up to 8 concurrent calls, poll for completion with `collect()`, or release a slot with `cancel()`.

</details>

<details>
<summary><strong><code>QNO::Bridge</code> &amp; <code>QNO::MsgPack</code></strong> — MessagePack-RPC over <code>LPUART1</code> &amp; virtual console (<code>qno_bridge.hpp</code>, <code>qno_msgpack.hpp</code>)</summary>

Sources: [`QNO/Inc/qno_bridge.hpp`](QNO/Inc/qno_bridge.hpp), [`QNO/Inc/qno_msgpack.hpp`](QNO/Inc/qno_msgpack.hpp)

* **Lifecycle & Virtual Console (`QNO::Bridge`):**
  * **`init()`**: Starts `LPUART1` DMA/IT reception, launches the `qno_bridge` worker task, and syncs with `arduino-router` (`$/reset`). Called automatically when `QNO_STDIO_BRIDGE_MONITOR = 1`.
  * **`isReady()`**: Returns `true` once `init()` has synced with `arduino-router`.
  * **`poll()`**: Processes pending RX frames manually (primarily for host testing).
  * **`isMonitorConnected()`**: Queries `arduino-router` (`mon/connected`) to check if a client is attached to TCP monitor port `7500`.
  * **`monitorWrite(data)` / `monitorRead(out_buf)` / `monitorReset()`**: Sends/receives console bytes over `mon/write` & `mon/read` RPCs (used internally by `_write`/`_read` when `QNO_STDIO_BRIDGE_MONITOR = 1`), or resets the virtual monitor stream.
* **RPC Registration & Invocation (`QNO::Bridge`):**
  * **`provide(method, fn)` / `provideRaw(method, handler, ctx)`**: Registers a named RPC method with `arduino-router` (`$/register`). Accepts free functions or captureless lambdas with arbitrary primitive/string arguments; `provideRaw` exposes raw `MsgPack::Reader` / `Writer` access.
  * **`unprovide(method)`**: Unregisters `method` from `arduino-router` (`$/unregister`).
  * **`call(method, out_result, args...)` / `callWithTimeout(method, timeout_ms, out_result, args...)`**: Blocking typed RPC call into Linux; automatically packs variadic `args...` into a MsgPack array and decodes the response into `out_result`.
  * **`callVoid(method, args...)` / `callRaw(method, packed_args, reply_buf, reply_len, timeout_ms)`**: Blocking call discarding the return value, or raw MsgPack call for strings/arrays/binary replies.
  * **`notify(method, args...)` / `notifyRaw(method, packed_args)`**: Fire-and-forget MessagePack-RPC notification (no response expected).
* **Zero-Allocation Codec (`QNO::MsgPack`):**
  * **`measureFrame(buf, out_len)`**: Scans a byte stream and returns `FrameStatus::COMPLETE`, `INCOMPLETE`, or `INVALID` along with the exact byte length of the first full MsgPack object.
  * **`Writer`**: Sequential encoder into a caller-supplied `std::span<uint8_t>` (`writeNil`, `writeBool`, `writeInt`, `writeUint`, `writeFloat`, `writeDouble`, `writeString`, `writeBin`, `writeArrayHeader`, `writeMapHeader`, `writeRaw`, generic `write(v)`, `written()`, `ok()`).
  * **`Reader`**: Sequential decoder over a `std::span<const uint8_t>` (`peekTag`, `isNil`, `readNil`, `readBool`, `readInt`, `readUint`, `readFloat`, `readDouble`, `readString`, `readBin`, `readArrayHeader`, `readMapHeader`, `skipValue`, `readRawValue`, generic `read(out)`, `remaining()`).

</details>

<details>
<summary><strong>Linux MPU Rail SDK</strong> — Python 3 (<code>qno_rail</code>) &amp; C++23 (<code>libqnorail.so</code>) clients for <code>qno-raild</code></summary>

Sources: [`Linux/qno-rail/python/qno_rail/client.py`](Linux/qno-rail/python/qno_rail/client.py), [`Linux/qno-rail/include/qno_rail.hpp`](Linux/qno-rail/include/qno_rail.hpp)

* **Python (`from qno_rail import RailClient`):**
  * **`RailClient(sock_path)`**: Connects to `qno-raild` over `/run/qno-rail/rail.sock` (supports `with RailClient() as rail:`).
  * **`rail.endpoint(pid)`**: Opens a subscribed `Endpoint` context manager with `notify()`, `poll(struct_cls, with_meta)`, `wait(timeout_ms, struct_cls, with_meta)`, `transmit()`, `respond(req_seq, reply)`, and `close()`.
  * **`rail.notify(pid, data)` / `rail.transmit(pid, req, res_cls, timeout_ms)` / `rail.respond(pid, req_seq, reply)`**: One-shot Data Plane calls accepting `bytes`, `str`, or packed `ctypes.Structure` / `ctypes` scalars.
  * **`rail.bind(fn_id, fn, arg_cls)` / `rail.unbind(fn_id)`**: Exposes a Python callable on vtable index `fn_id` for the STM32 to invoke.
  * **`rail.trigger(fn_id, arg)` / `rail.call(fn_id, arg, ret_cls, timeout_ms)`**: Fire-and-forget or blocking MPU→MCU RPC calls.
  * **`rail.call_async(fn_id, arg)` / `rail.collect(token, ret_cls)` / `rail.cancel(token)`**: Non-blocking pipelined MPU→MCU RPCs returning a `CallToken`.
* **C++23 (`qno::rail::Client`, link `-lqnorail`):**
  * Mirrors the MCU/Python API with `connect()`, `disconnect()`, `subscribe(pid)` / `unsubscribe(pid)`, `notify()`, `poll()`, `wait()`, `transmit()`, `bindRaw()` / `unbind()`, `trigger()`, and `call()`.

</details>

<details>
<summary><strong><code>QNO::SPI</code></strong> — Thread-safe <code>SPI2</code> master with auto-DMA &amp; async (<code>qno_spi.hpp</code>)</summary>

Source: [`QNO/Inc/qno_spi.hpp`](QNO/Inc/qno_spi.hpp) (`D13` SCK, `D12` MISO, `D11` MOSI; `GPDMA1` Ch6/Ch7)

* **Types:** `Mode` (`MODE0..MODE3`), `Prescaler` (`DIV2..DIV256`), `BitOrder` (`MSB_FIRST`, `LSB_FIRST`), `Config` (`mode`, `prescaler`, `bit_order`, `cs_active_low`), `Segment` (`tx`, `rx`, `fill_byte` for multi-segment transfers), `AsyncCallback` (`void (*)(bool ok, void* ctx)`).
* **Bus Control:** `isBusy()`, `waitDone(timeout_ms)`, `abort()`.
* **`QNO::SPI::Device`** (lightweight per-chip handle storing CS pin + bus config):
  * **`open(cs_pin, cfg)` / `close()` / `isOpen()` / `config()`**: Initializes/releases the chip-select GPIO and binds device settings (reconfigures `SPI2` automatically only when switching between devices with different modes/prescalers).
  * **`write(data, timeout_ms)` / `read(out, fill_byte, timeout_ms)` / `transfer(tx, rx, timeout_ms)`**: Blocking transfers (auto-yield via `GPDMA1` when size `> 16 B`).
  * **`transact(segments, timeout_ms)`**: Runs multiple `Segment` steps under a **single continuous CS assertion** (e.g., command + dummy + payload).
  * **`writeAsync(...)` / `readAsync(...)` / `transferAsync(...)`**: Non-blocking `GPDMA1` transfers that assert CS, release CS and the bus automatically inside the completion/error ISR, and invoke `AsyncCallback`.

</details>

<details>
<summary><strong><code>QNO::I2C</code></strong> — Dual-bus <code>I2C2</code> &amp; <code>I2C4</code> master with auto-DMA, async &amp; bus recovery (<code>qno_i2c.hpp</code>)</summary>

Source: [`QNO/Inc/qno_i2c.hpp`](QNO/Inc/qno_i2c.hpp) (`Bus::BUS2`: `D20`/`D21` Ch10/11; `Bus::BUS4`: `PD13`/`PD12` Ch12/13)

* **Types:** `Bus` (`BUS2`, `BUS4`), `Speed` (`STANDARD_100K`, `FAST_400K`, `FAST_PLUS_1M`), `RegSize` (`BITS_8`, `BITS_16`), `AsyncCallback`.
* **Bus Utilities:** `setSpeed(bus, speed)`, `probe(bus, addr7)`, `scan(bus, out_addrs)`, `recover(bus)` (clocks 9 SCL pulses + STOP condition to unstick a slave holding SDA low), `isBusy(bus)`, `waitDone(bus, timeout_ms)`, `abort(bus)`.
* **Bus & `QNO::I2C::Device` Transfers:**
  * Blocking (auto-DMA when size `> 8 B`): `write()`, `read()`, `writeRead()`, `writeReg()`, `readReg()`, `writeReg8()`, `readReg8()`.
  * Non-blocking `GPDMA1`: `writeAsync()`, `readAsync()`, `writeRegAsync()`, `readRegAsync()`.
  * `QNO::I2C::Device(bus, addr7, reg_size)` binds a 7-bit address and register width so call sites omit bus/address repetition.

</details>

<details>
<summary><strong><code>QNO::UART</code></strong> — <code>USART1</code> with 512 B background DMA+IDLE RX ring &amp; async TX (<code>qno_uart.hpp</code>)</summary>

Source: [`QNO/Inc/qno_uart.hpp`](QNO/Inc/qno_uart.hpp) (`D1` TX / `D0` RX; `GPDMA1` Ch8 RX / Ch9 TX)

* **Types:** `Parity` (`NONE`, `EVEN`, `ODD`), `StopBits` (`ONE`, `TWO`), `Config` (`baud`, `parity`, `stop_bits`), `AsyncCallback`.
* **Configuration & Diagnostics:** `configure(cfg)`, `baudRate()`, `available()`, `flushRx()`, `rxOverruns()`.
* **TX:** `write(span)`, `write(string_view)`, `writeByte(b)` (auto-DMA when size `> 16 B`), plus non-blocking `writeAsync()`, `isTxBusy()`, `waitTxDone()`, `abortTx()`.
* **RX (Background 512 B DMA+IDLE Ring):** `read(out, timeout_ms)`, `readExact(out, timeout_ms)`, `readByte(out, timeout_ms)`, `readLine(out, timeout_ms, delim = '\n')`.

</details>

<details>
<summary><strong><code>QNO::CAN</code></strong> — Bosch <code>FDCAN1</code> Classic CAN &amp; CAN-FD with BRS and hardware filters (<code>qno_can.hpp</code>)</summary>

Source: [`QNO/Inc/qno_can.hpp`](QNO/Inc/qno_can.hpp) (`D4` TX / `D5` RX; 80 MHz `PLL1Q`)

* **Types:** `Bitrate` (`KBPS_125`, `KBPS_250`, `KBPS_500`, `MBPS_1`), `DataBitrate` (`MBPS_1`, `MBPS_2`, `MBPS_4`, `MBPS_5`), `Mode` (`NORMAL`, `LOOPBACK_INTERNAL`, `LOOPBACK_EXTERNAL`, `BUS_MONITOR`), `FilterType` (`MASK`, `RANGE`, `DUAL`), `Config`, `Frame` (up to 64 B payload, 11/29-bit ID, RTR/FD/BRS/timestamp), `Filter`, `Status` (live hardware TX/RX error counters, `error_passive`, `warning`, `bus_off`, `rx_overruns`), `RxCallback`.
* **Control & I/O:** `configure(cfg)`, `start()`, `stop()`, `isRunning()`, `addFilter(filter)` (28 std + 8 ext hardware filters routed to FIFO0/1), `setRxCallback(cb, ctx)`, `send(frame, timeout_ms)`, `receive(out, timeout_ms)`, `available()`, `flushRx()`, `txFreeSlots()`, `status()`.

</details>

<details>
<summary><strong><code>QNO::SAI</code></strong> — <code>SAI1_Block_A</code> circular double-buffered ping-pong audio RX (<code>qno_sai.hpp</code>)</summary>

Source: [`QNO/Inc/qno_sai.hpp`](QNO/Inc/qno_sai.hpp) (`PE2`/`PE6` PDM/audio RX; `GPDMA1` Ch14 circular linked-list)

* **Types:** `SampleRate` (`HZ_8K`, `HZ_16K`, `HZ_32K`, `HZ_44K`, `HZ_48K`, `HZ_96K`), `StreamCallback` (`void (*)(std::span<const uint8_t> half_buf, bool second_half, void* ctx)`), `ErrorCallback`.
* **Streaming & Capture:** `setSampleRate(rate)`, `sampleRate()`, `startStream(ring_buf, cb, ctx, err_cb)` (zero-copy double-buffered ping-pong DMA), `pauseStream()`, `resumeStream()`, `stopStream()`, `isStreaming()`, blocking one-shot `read(out, timeout_ms)`, plus ISR counters `rxHalfCount()`, `rxFullCount()`, `errorCount()`.

</details>

<details>
<summary><strong><code>QNO::Pssi</code></strong> — 8-bit parallel synchronous bus with dynamic half-duplex DMA (<code>qno_pssi.hpp</code>)</summary>

Source: [`QNO/Inc/qno_pssi.hpp`](QNO/Inc/qno_pssi.hpp) (`PSSI`; `GPDMA1` Ch15)

* **Types:** `ClockEdge` (`FALLING`, `RISING`), `ControlMode` (`DE_RDY_ALT`, `DE_ONLY`, `RDY_ONLY`, `DISABLED`), `Config` (`clock_edge`, `control`, `de_active_high`, `rdy_active_high`), `AsyncCallback`.
* **Control & I/O:** `configure(cfg)`, `isBusy()`, `waitDone(timeout_ms)`, `abort()`, blocking `receive(out)` / `transmit(data)` (auto-DMA for 4-byte-aligned buffers `> 16 B`), and WORD-aligned non-blocking `receiveAsync(out_words, cb, ctx)` / `transmitAsync(words, cb, ctx)`.

</details>

<details>
<summary><strong><code>QNO::Task</code> &amp; <code>QNO::ThisTask</code></strong> — Zero-heap static RAII FreeRTOS tasks (<code>qno_task.hpp</code>)</summary>

Source: [`QNO/Inc/qno_task.hpp`](QNO/Inc/qno_task.hpp)

* **Types:** `TaskPriority` (`IDLE`, `LOW`, `NORMAL`, `HIGH`, `REALTIME`), `TaskFn` (`void (*)(void* arg)`).
* **`QNO::Task<StackBytes = 1024>`:**
  * **`Task(name, fn, prio = TaskPriority::LOW)`**: Pure constructor (safe for global/static objects before scheduler boot); `~Task()` stops and synchronously reaps the task before stack storage is destroyed.
  * **`start(arg = nullptr)`**: Spawns the static task via `xTaskCreateStatic`; restartable after `join()` or `stop()`.
  * **`stop(timeout_ms = 500)`**: Signals `ThisTask::shouldStop()`, waits up to `timeout_ms` for cooperative exit, and safely force-deletes on timeout.
  * **`join(timeout_ms = WAIT_FOREVER)`**: Blocks until a one-shot task returns naturally and synchronously reaps its TCB.
  * **`isRunning()` / `suspend()` / `resume()` / `stackHighWaterMark()` / `nativeHandle()`**: Live task control and free stack headroom in bytes.
* **`QNO::ThisTask`:** `sleep(ms)`, `yield()`, `shouldStop()`, `stackHighWaterMark()`.

</details>

<details>
<summary><strong><code>QNO::GPIO</code></strong> — Digital I/O &amp; hardware EXTI interrupts (<code>qno_gpio.hpp</code>)</summary>

Source: [`QNO/Inc/qno_gpio.hpp`](QNO/Inc/qno_gpio.hpp)

* **Enums & Structs:**
  * **`QNO::Pins`**: Pin identifiers `D0–D13`, `A0–A5` (aliased as `D14–D19`), `D20–D21` (`SDA`/`SCL`), and onboard active-low RGB channels `LED3_R/G/B`, `LED4_R/G/B` (`LED_BUILTIN = LED3_R`).
  * **`Pull`** (`NOPULL`, `PULLUP`, `PULLDOWN`), **`Logic`** (`LOW`, `HIGH`), **`Speed`** (`LOW`, `MEDIUM`, `HIGH`, `VERY_HIGH`), **`Edge`** (`RISING`, `FALLING`, `RISING_FALLING`), **`OutputMode`** (`PUSHPULL`, `OPENDRAIN`), and **`RawPin`** (`GPIO_TypeDef* port`, `uint16_t mask`).
* **Functions:**
  * **`initIn(pin, pull)`**: Configures `pin` as a digital input with the selected pull resistor.
  * **`initOut(pin, out, initial, slew)`**: Configures `pin` as push-pull or open-drain output, setting `initial` logic level before enabling the driver to avoid glitches.
  * **`release(pin)`**: De-initializes `pin` back to its reset state.
  * **`digitalOut(pin, val)` / `digitalIn(pin)` / `digitalToggle(pin)`**: Writes, reads, or atomically toggles a pin's logic state.
  * **`getRaw(pin)`**: Resolves a `QNO::Pins` enum to its underlying STM32 `GPIO_TypeDef*` port and pin bitmask.
  * **`attachInterrupt(pin, isr, edge, arg, pull)` / `detachInterrupt(pin)`**: Configures an EXTI line with a user callback (`void (*)(void*)`) and enables/disables its NVIC IRQ.

</details>

<details>
<summary><strong><code>QNO::Signal</code></strong> — 14-bit ADC, 12-bit DAC, CORDIC+DMA waveforms &amp; PWM (<code>qno_signal.hpp</code>)</summary>

Source: [`QNO/Inc/qno_signal.hpp`](QNO/Inc/qno_signal.hpp)

* **Constants & Enums:** `ADC_14_MAX` (`16383`), `ADC_INVALID` (`0xFFFF`), `DAC_12_MAX` (`4095`), `DAC_12_50` (`2047`), `PWM_DUTY_MAX` (`0xFFFFFFFFU`), `PWM_DUTY_50` (`0x7FFFFFFFU`), and `Waveform` (`SINE`, `SQUARE`, `TRIANGLE`, `SAWTOOTH`, `IMPULSE`).
* **Functions:**
  * **`initIn(pin)` / `initOut(pin, initial)`**: Configures an analog pin for 14-bit `ADC1` input (`A0–A5`) or 12-bit `DAC1` output (`A0–A1`).
  * **`analogIn(pin)`**: Performs a mutex-guarded 14-bit `ADC1` conversion (`0..16383`, or `ADC_INVALID` on error).
  * **`analogOut(pin, value)`**: Directly sets 12-bit `DAC1` output (`0..4095`).
  * **`analogGenerator(pin, wave, frequency, amplitude, phase, offset)` / `stopAnalogGenerator(pin)`**: Synthesizes a continuous waveform via hardware `CORDIC` + `TIM7` + `GPDMA1` circular DMA into `DAC1` (clamped safely to `[0, VREF]`).
  * **`PWMGenerator(pin, duty, frequency)` / `stopPWMGenerator(pin)`**: Configures hardware `TIM1`/`TIM3`/`TIM4` PWM with 32-bit duty scaling (`0..UINT32_MAX`) and automatically rescales active sibling channels sharing the same timer when `frequency` changes.

</details>

<details>
<summary><strong><code>QNO::LED</code></strong> — Onboard RGB LEDs &amp; 8×13 Charlieplexed BAM matrix (<code>qno_leds.hpp</code>)</summary>

Source: [`QNO/Inc/qno_leds.hpp`](QNO/Inc/qno_leds.hpp)

* **Types:** `LEDMatrix` (`std::array<std::array<uint8_t, 13>, 8>`), `RGBLED` (`LED3`, `LED4`), `RGBChannels` (`R`, `G`, `B` in `0..255`).
* **Functions:**
  * **`matrixUpdate(mat)`**: Rebuilds the back buffer and atomically swaps it into the `TIM16` 5-bit BAM scanner ISR (~6.7 kHz).
  * **`setMatrixLED(column, row, pwm)`**: Updates a single pixel (`0..255` brightness) in the 8×13 matrix.
  * **`clearMatrix()`**: Blanks all 104 matrix LEDs.
  * **`updateRGBLED(led, channels)`**: Updates `TIM5` (`LED3`) or `TIM8` complementary channels (`LED4`) RGB PWM brightness.

</details>

<details>
<summary><strong><code>QNO::Time</code></strong> — 64-bit monotonic <code>TIM2</code> timestamps &amp; LSE RTC (<code>qno_time.hpp</code>)</summary>

Source: [`QNO/Inc/qno_time.hpp`](QNO/Inc/qno_time.hpp)

* **Types:** `DateTime` (`year` `0..99` representing `20XX`, `month` `1..12`, `day` `1..31`, `hour` `0..23`, `minute` `0..59`, `second` `0..59`, `milliseconds` `0..999`, `weekday` `1..7`).
* **Functions:**
  * **`micros()` / `millis()`**: Lock-free 64-bit monotonic uptime counters backed by 32-bit hardware `TIM2` + overflow extension.
  * **`isRTCValid()`**: Checks the dedicated RTC backup sentinel register (`RTC_BKP_DR24`) to determine whether the LSE RTC holds a valid time across resets.
  * **`setRTC(dt)` / `getRTC()`**: Thread-safe calendar & millisecond sub-second RTC read/write.

</details>

<details>
<summary><strong><code>QNO::Lock</code></strong> — Zero-heap static FreeRTOS Mutex, LockGuard &amp; Semaphore (<code>qno_lock.hpp</code>)</summary>

Source: [`QNO/Inc/qno_lock.hpp`](QNO/Inc/qno_lock.hpp)

* **Constants:** `NO_WAIT` (`0`) for non-blocking try-locks, `WAIT_FOREVER` (`-1`) for indefinite blocking.
* **`QNO::Mutex`** (priority-inheritance mutex):
  * **`init()`**: Creates the static FreeRTOS mutex in place.
  * **`lock(timeout)` / `unlock()`**: Acquires (with optional ms timeout) or releases the mutex.
  * **`access(cb, timeout)`**: Acquires the mutex, invokes lambda `cb()`, and releases automatically; returns `false` on timeout.
* **`QNO::LockGuard`**: Scoped RAII wrapper (`QNO::LockGuard g(mtx, timeout); if (g) { ... }`) that unlocks automatically on scope exit.
* **`QNO::Semaphore`** (binary or counting):
  * **`init(max_count, initial_count)`**: Creates a static binary (`max_count == 1`) or counting (`max_count > 1`) semaphore.
  * **`wait(timeout)` / `post()`**: Task-context take and give.
  * **`waitFromISR()` / `postFromISR()`**: ISR-safe take and give with automatic deferred context-switch trigger (`portYIELD_FROM_ISR`).

</details>

<details>
<summary><strong><code>QNO::Sys</code>, <code>QNO::Logging</code> &amp; Configuration Switches</strong> (<code>qno_sys.hpp</code>, <code>qno_logging.hpp</code>, <code>qno_config.hpp</code>)</summary>

Sources: [`QNO/Inc/qno_sys.hpp`](QNO/Inc/qno_sys.hpp), [`QNO/Inc/qno_logging.hpp`](QNO/Inc/qno_logging.hpp), [`QNO/Inc/qno_config.hpp`](QNO/Inc/qno_config.hpp)

* **`QNO::Sys`:**
  * **Types:** `ResetReason` (`UNKNOWN`, `POWER_ON`, `PIN`, `SOFTWARE`, `WATCHDOG`, `LOW_POWER`), `HeapStats` (`free_bytes`, `min_ever_free_bytes`).
  * **`getHeapStats()`**: Returns current and historical minimum free bytes in FreeRTOS `heap_4`.
  * **`getCurrentTaskStackHighWaterMark()`**: Returns the minimum remaining free stack of the calling task in **bytes**.
  * **`getResetReason()`**: Returns the hardware reset cause latched from `RCC->CSR` at boot.
  * **`getUniqueID()`**: Reads the factory-programmed 96-bit STM32U585 silicon UID as `std::array<uint32_t, 3>`.
  * **`reset()`**: Issues an immediate `NVIC_SystemReset()`.
* **`QNO::Logging` & Runtime Guards:**
  * **Log Functions:** `LOG(text)`, `WARN(text)`, `CRITICAL(text)` (ANSI-colored, compiled out when `ENABLE_LOGGING` is undefined), and `[[noreturn]] FATAL(text)` (always active — dumps crash message over raw polled UART and halts).
  * **Runtime Guard Macros** (compiled out when `RUNTIME_CHECKS = 0`): `QNO_CHECK_WARN(cond, msg)`, `QNO_CHECK_CRITICAL(cond, msg, ...)`, `QNO_CHECK_FATAL(cond, msg)`.
* **Configuration Switches (`qno_config.hpp`):**
  * **`ENABLE_LOGGING`** (`1`) / **`RUNTIME_CHECKS`** (`1`): Toggle non-fatal logs and runtime parameter/ISR guards.
  * **`QNO_STDIO_LPUART1`** (`1`) / **`QNO_STDIO_BRIDGE_MONITOR`** (`1`): Select `LPUART1` vs `USART1` stdio and Bridge virtual console tunneling.
  * **`QNO_RAIL_SLOT_SIZE`** (`256`) / **`QNO_RAIL_ALLOW_SHARED_CHANNELS`** (`0`) / **`QNO_RAIL_ENDPOINT_QUEUE_DEPTH`** (`8`) / **`QNO_RAIL_MAX_RPC_FUNCS`** (`64`): Rail SPI3 wire slot size (power-of-2: `32`–`512`), endpoint sharing, queue depth, and RPC vtable size.
  * **`MAIN_STACK_DEPTH`** (`8192 B`) / **`TASK_STACK_DEPTH`** (`1024 B`) / **`MAIN_PRIORITY`** / **`TASK_PRIORITY`**: User task stack sizes and FreeRTOS priorities (verified by `static_assert`).

</details>

---

## Building, Flashing & Deploying

### Prerequisites
* **Host (Windows/Linux):** `arm-none-eabi-gcc`/`g++` (GCC 13+ with C++23), `cmake` (>= 3.22), `ninja`, OpenSSH (`ssh`/`scp`), and a host `g++` for unit tests.
* **UNO Q Linux MPU:** `g++`, `make`, and `python3` installed (`sudo apt update && sudo apt install -y g++ make`), plus your user in the `arduino-router` group for Bridge peer scripts (`sudo usermod -aG arduino-router arduino`).
* Update `$UNOQ_IP` in [`flash.ps1`](flash.ps1) and [`Linux/deploy.ps1`](Linux/deploy.ps1) to match your board's IP address.

### 1. Deploy the Linux MPU Rail Stack (One-Time / After `Linux/` Edits)
```powershell
.\Linux\deploy.ps1
```
Uploads `Linux/`, compiles `qno-raild` and `libqnorail.so` natively on `aarch64`, installs the `qno_rail` Python package globally, and enables `qno-raild.service` to start on boot.

Verify the daemon is active:
```powershell
ssh arduino@<UNOQ_IP> "systemctl status qno-raild --no-pager"
```

### 2. Build & Flash MCU Firmware
```powershell
# Build and flash Debug firmware via OpenOCD SWD over SSH
.\flash.ps1 -Build

# Build Release firmware, flash, and attach live console monitor
.\flash.ps1 -Preset Release -Build -Monitor
```
`flash.ps1` automatically detects whether `arduino-router` is running on the MPU and attaches either to Bridge Virtual Monitor (`127.0.0.1:7500`) or directly to raw `/dev/ttyHS1`.

---

## Verification & Benchmarks

QNO-OS uses a two-tier verification workflow driven by [`test.ps1`](test.ps1):

### Tier 1 — Host Unit Tests (`Tests/Unit/`, `doctest`)
Compiles `QNO/Src/*.cpp` natively on the host against deterministic STM32U5 HAL, FreeRTOS, and GPDMA1/peripheral fakes.
```powershell
.\test.ps1                 # Build & run all 16 CTest suites
.\test.ps1 -Filter rail    # Run a single suite
.\test.ps1 -Verbose        # Detailed doctest output
```
* **Result:** **16/16 suites passed, 4,285 assertions** in **~0.79 s** (`test_lock`, `test_time`, `test_gpio`, `test_signal`, `test_leds`, `test_sys`, `test_msgpack`, `test_bridge`, `test_rail`, `test_spi`, `test_i2c`, `test_uart`, `test_can`, `test_sai`, `test_pssi`, `test_task` — including 1,000-frame fuzz, 8-bit sequence wraparound, and CRC fault injection).

### Tier 2 — On-Target Hardware Verification Suite (`Tests/Hardware/`)
Replaces `Src/` via `-DQNO_HW_TESTS=ON`, builds a full-system **1.69 MB dual-bank firmware image** (`82.7%` Flash spanning Bank 1 & Bank 2, `46.1%` SRAM), flashes the STM32U585, launches live Linux companion peers (`bridge_peer.py` + `rail_peer.py`), and exercises both processors end-to-end (running all worker tasks through `QNO::Task`):
```powershell
.\test.ps1 -Hardware -Monitor
```
* **Result:** **1,708 passed, 0 failed** (`0 B` heap leak, `0` SPI3 CRC/length/DMA errors across 595 TX / 312 RX frames, `0` FDCAN1 bus/protocol errors).

### Measured Hardware Benchmarks (STM32U585 @ 160 MHz ↔ UNO Q ARM64 Linux)

| Subsystem / Workload | Measured Result |
| :--- | :--- |
| **`QNO::Bridge` Sync RPC (`LPUART1`, 115200 baud)** | ~5.54 ms avg RTT (50 calls in 277 ms) |
| **`QNO::Rail` Sync RPC (`SPI3`, 12 MHz GPDMA1)** | **~1.76 ms avg RTT** (50 calls in 87 ms — **3.1× faster**) |
| **`QNO::Rail` Bank-2 Flash → Linux SHA-256 Stream** | 64 × 1 KB multi-chunk blobs in 311 ms (~205 KB/s w/ per-KB RPC verify) |
| **`QNO::CAN` 2-Task Classic + CAN-FD (`32 B @ 4M BRS`)** | **64 mixed frames in 10.5 ms** (80 MHz `FDCAN1` loopback, 0 drops, 0 errors) |
| **Dual-Bus Concurrent Load (9 active contexts)** | 5 STM32 tasks + `qno_bridge` + `qno_rail` + 6.7 kHz BAM ISR + 3 Linux threads in 278 ms (0 errors, 0 B leak) |
| **Hardware SHA-256 (`HASH` peripheral, 512 KB Flash)** | **20.3 MB/s** (25.8 ms vs 658 ms SW on 256 KB — **49× speedup**) |
| **Hardware CRC-32 (`CRC` peripheral, 512 KB Flash)** | 50.7 ms vs 609 ms SW (**12× speedup**) |
| **Hardware AES-128-CBC (`CRYP`, 128 KB enc+dec)** | ~3.17 MB/s (NIST ECB/CBC/CTR verified) |
| **Hardware TRNG (`RNG`, 16 KB entropy)** | ~2.95 MB/s, Shannon entropy `7.98 bits/B` |
| **Hardware CORDIC (96 cos/sin/atan2/hypot/sqrt)** | 296 µs total (~3.1 µs/op) |
| **Hardware FMAC (48 × 128-sample Q15 FIR/IIR)** | 6,144 samples verified bit-close vs software Q15 MAC |
| **`QNO::Time::micros()` (`TIM2` 64-bit read)** | ~1.2 µs/call (10,000 monotonic reads in 12.0 ms) |
| **Dual-Bank Flash XIP Verify (1,280 KB Bank 1 + 2)** | 94.4 ms (~13.8 MB/s) |
| **128 KB SRAM Arena + 12-Task RTOS Mesh** | 64 KB `memcpy` @ ~25 MB/s; 12 tasks + StreamBuffer + EventGroup + 4,800 recursive locks + timers (min HWM 1,004 B) |

---

## Constraints & Hardware Rules

* **No Exceptions or RTTI:** Firmware builds with `-fno-exceptions -fno-rtti -fno-threadsafe-statics`. All error paths use explicit `bool` returns, `QNO::Logging`, or fault hooks.
* **Static Allocation for `QNO::Rail::Endpoint`:** With `QNO_RAIL_SLOT_SIZE = 256` and `QNO_RAIL_ENDPOINT_QUEUE_DEPTH = 8`, each `Endpoint` occupies ~2 KB of RAM. Always allocate `Endpoint`s statically or at file scope rather than on small FreeRTOS task stacks.
* **Bus Ownership on Linux MPU:**
  * `/dev/ttyHS1` (`LPUART1`) is owned by `arduino-router.service` when `QNO::Bridge` is active.
  * `/dev/spidev0.0` (`SPI3`) is owned exclusively by `qno-raild.service` — user processes connect via `/run/qno-rail/rail.sock`, never by opening `spidev0.0` directly.
* **Slot Size Parity:** If you change `QNO_RAIL_SLOT_SIZE` in `QNO/Inc/qno_config.hpp`, update `SLOT_SIZE` in `Linux/protocol/rail_protocol.hpp` to match and re-run `.\Linux\deploy.ps1`.
* **Interrupt Priority Ceiling:** Any ISR calling FreeRTOS `FromISR` APIs (including `QNO::GPIO` EXTI callbacks, `LPUART1`, `USART1`, `SPI2`/`SPI3`, `I2C2`/`I2C4`, `FDCAN1`, `SAI1`, `PSSI`, and all `GPDMA1` channels) must have an NVIC priority numerically `>= configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY` (`5`; CubeMX configures all peripheral/DMA IRQs at priority `6`).
* **CMSIS Peripheral Macro Safety:** Because STM32U5 CMSIS headers define preprocessor macros like `PSSI`, `I2C2`, and `I2C4`, the QNO wrappers intentionally use `QNO::Pssi` and `QNO::I2C::Bus::BUS2` / `BUS4` so headers compile cleanly alongside STM32 HAL.
* **Async DMA Buffer Lifetime:** For all `*Async()` bus APIs (`QNO::SPI`, `QNO::I2C`, `QNO::UART`, `QNO::Pssi`) and `QNO::SAI::startStream()`, caller-provided buffers must stay alive (static or task-owned) until the completion callback fires or `waitDone()` / `stopStream()` returns.
* **`GPIOF` Matrix Safety:** The 8×13 Charlieplexed LED matrix shares `GPIOF` (`PF0..PF10`). `QNO::LED` preserves `PF11..PF15` atomically during matrix refreshes — avoid modifying `PF0..PF10` directly while the matrix scanner is running.
* **STM32CubeMX Regeneration:** All custom boot hooks and IRQ forwarders live inside `/* USER CODE BEGIN */` / `/* USER CODE END */` blocks in `Core/`, so regenerating from `QNO-OS.ioc` preserves QNO-OS integration.
