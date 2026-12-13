# QNO-OS Linux MPU Rail Stack

Companion Linux software for **QNO::Rail** — high-speed binary IPC & O(1) vector-table RPC between the Arduino UNO Q's Qualcomm Linux MPU (`/dev/spidev0.0`) and STM32U585 MCU (`SPI3` + GPDMA1).

## Layout
- `protocol/rail_protocol.hpp` — Shared 8-byte SPI wire header, flags, CRC-16-CCITT, and Unix-socket IPC framing.
- `qno-raild/` — C++ systemd daemon (`qno-raild` + `qno-raild.service`) owning `/dev/spidev0.0` and routing clients over `/run/qno-rail/rail.sock`.
- `qno-rail/` — Client library: C/C++ shared object (`libqnorail.so`, headers in `include/`) and zero-dependency Python 3 wrapper (`python/qno_rail/`).
- `Makefile` & `install.sh` — Native `aarch64` build and systemd boot-on-startup installer.
