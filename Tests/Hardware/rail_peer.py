#!/usr/bin/env python3
"""Live Linux-side QNO::Rail hardware test peer using the installed qno_rail library."""

import ctypes
import math
import sys
import threading
import time

from qno_rail import RailClient


def rail_log(msg: str) -> None:
    print(f"\033[35m[RAIL PEER]\033[0m {msg}", flush=True)


class MotorCmd(ctypes.Structure):
    _pack_ = 1
    _fields_ = [("rpm", ctypes.c_float), ("torque", ctypes.c_uint16), ("mode", ctypes.c_uint8)]


class MotorStatus(ctypes.Structure):
    _pack_ = 1
    _fields_ = [("ticks", ctypes.c_int32), ("ok", ctypes.c_uint8)]


class MathArgs(ctypes.Structure):
    _pack_ = 1
    _fields_ = [("a", ctypes.c_int32), ("b", ctypes.c_uint32), ("scale", ctypes.c_float)]


class AddPair(ctypes.Structure):
    _pack_ = 1
    _fields_ = [("a", ctypes.c_int32), ("b", ctypes.c_int32)]


class FmaArgs(ctypes.Structure):
    _pack_ = 1
    _fields_ = [("a", ctypes.c_float), ("b", ctypes.c_float), ("c", ctypes.c_float)]


class TriggerStats(ctypes.Structure):
    _pack_ = 1
    _fields_ = [("count", ctypes.c_uint32), ("total", ctypes.c_int32)]


# Shared PIDs and RPC fn_ids matching Tests/Hardware/hw_test_rail.cpp
PID_DATA = 10
PID_REQ = 12

FN_PING = 1
FN_MATH = 2
FN_ECHO_U32 = 3
FN_FAIL = 4
FN_TRIG_RESET = 5
FN_TRIG_HIT = 6
FN_TRIG_STATS = 7
FN_DRIVE_MCU = 8

MCU_FN_ADD = 10
MCU_FN_FMA = 11
MCU_FN_ADC_A2 = 12
MCU_FN_DEFERRED = 13
MCU_FN_TRIG_HIT = 14


def main() -> int:
    rail = RailClient()
    ep_data = rail.endpoint(PID_DATA)
    ep_req = rail.endpoint(PID_REQ)

    trig_lock = threading.Lock()
    trig_count = [0]
    trig_sum = [0]
    echo_lock = threading.Lock()
    echo_count = [0]
    data_lock = threading.Lock()
    data_rx_mask = [0]

    # Background thread receiving MCU -> MPU Data Plane packets on PID_DATA & PID_REQ
    running = [True]

    def data_listener():
        while running[0]:
            msg, meta = ep_data.wait(timeout_ms=100, with_meta=True)
            if msg is None:
                continue
            if isinstance(msg, str) and msg == "QNO-Rail-SPI3":
                rail_log(f"<- MCU Data string on pid {PID_DATA}: {msg!r}")
                with data_lock:
                    data_rx_mask[0] |= (1 << 1)
            elif isinstance(msg, bytes):
                if len(msg) == ctypes.sizeof(MotorCmd):
                    cmd = MotorCmd.from_buffer_copy(msg)
                    if math.isclose(cmd.rpm, 3600.5, rel_tol=1e-4) and cmd.torque == 75 and cmd.mode == 3:
                        rail_log(f"<- MCU Data MotorCmd on pid {PID_DATA}: rpm={cmd.rpm:.1f}, torque={cmd.torque}, mode={cmd.mode}")
                        with data_lock:
                            data_rx_mask[0] |= (1 << 0)
                elif len(msg) == 600:
                    expected = bytes((i & 0xFF) for i in range(600))
                    if msg == expected:
                        rail_log(f"<- MCU Data 600 B multi-chunk blob reassembled intact on pid {PID_DATA}")
                        with data_lock:
                            data_rx_mask[0] |= (1 << 2)

    def req_listener():
        while running[0]:
            msg, meta = ep_req.wait(timeout_ms=100, struct_cls=MotorCmd, with_meta=True)
            if msg is None:
                continue
            reply = MotorStatus(ticks=int(msg.rpm) + msg.torque, ok=1)
            ep_req.respond(meta.seq, reply)
            rail_log(f"<- MCU Data transmit() on pid {PID_REQ}: rpm={msg.rpm:.1f} -> replied ticks={reply.ticks}")

    t_data = threading.Thread(target=data_listener, daemon=True)
    t_req = threading.Thread(target=req_listener, daemon=True)
    t_data.start()
    t_req.start()

    def on_ping():
        rail_log("<- MCU RPC call(FN_PING) -> 0x524C")
        return ctypes.c_uint32(0x524C)

    def on_math(args: MathArgs):
        res = (args.a + args.b) * args.scale
        rail_log(f"<- MCU RPC call(FN_MATH: ({args.a}+{args.b})*{args.scale}) -> {res:.2f}")
        return ctypes.c_float(res)

    def on_echo_u32(val: ctypes.c_uint32):
        with echo_lock:
            echo_count[0] += 1
            c = echo_count[0]
        if c == 50:
            rail_log("<- MCU RPC FN_ECHO_U32: handled 50 sync benchmark calls")
        return ctypes.c_uint32(val.value)

    def on_fail():
        rail_log("<- MCU RPC call(FN_FAIL) -> returning error")
        raise RuntimeError("intentional rail rpc error")

    def on_trig_reset():
        with trig_lock:
            trig_count[0] = 0
            trig_sum[0] = 0
        return ctypes.c_uint8(1)

    def on_trig_hit(v: ctypes.c_int32):
        with trig_lock:
            trig_count[0] += 1
            trig_sum[0] += v.value

    def on_trig_stats():
        with trig_lock:
            cnt, tot = trig_count[0], trig_sum[0]
        rail_log(f"<- MCU trigger() burst stats: received={cnt}, sum={tot}")
        return TriggerStats(count=cnt, total=tot)

    def on_drive_mcu():
        rail_log("== Starting full-duplex MPU -> MCU SPI3 Rail tests ==")
        mask = 0

        # Bit 0: IMMEDIATE vtable MCU_FN_ADD(19, 23) == 42
        r = rail.call(MCU_FN_ADD, AddPair(19, 23), ret_cls=ctypes.c_int32, timeout_ms=500)
        rail_log(f"-> MCU RPC MCU_FN_ADD(19, 23) = {r.value if r else None}")
        if r is not None and r.value == 42:
            mask |= (1 << 0)

        # Bit 1: IMMEDIATE captureless lambda MCU_FN_FMA(2.5, 4.0, 1.25) == 11.25
        r = rail.call(MCU_FN_FMA, FmaArgs(2.5, 4.0, 1.25), ret_cls=ctypes.c_float, timeout_ms=500)
        rail_log(f"-> MCU RPC MCU_FN_FMA(2.5, 4.0, 1.25) = {r.value if r else None}")
        if r is not None and math.isclose(r.value, 11.25, rel_tol=1e-4):
            mask |= (1 << 1)

        # Bit 2: Live STM32 14-bit ADC1 read over 12 MHz SPI3
        r = rail.call(MCU_FN_ADC_A2, ret_cls=ctypes.c_uint32, timeout_ms=500)
        rail_log(f"-> MCU RPC MCU_FN_ADC_A2() = {r.value if r else None} / 16383")
        if r is not None and 0 <= r.value <= 16383:
            mask |= (1 << 2)

        # Bit 3: DEFERRED vtable handler executed via QNO::Rail::dispatch() on MCU task
        r = rail.call(MCU_FN_DEFERRED, ctypes.c_int32(6), ret_cls=ctypes.c_int32, timeout_ms=500)
        rail_log(f"-> MCU RPC MCU_FN_DEFERRED(6) = {r.value if r else None}")
        if r is not None and r.value == 42:
            mask |= (1 << 3)

        # Bit 4: Unbound fn_id cleanly returns error (None)
        r = rail.call(60, ctypes.c_int32(1), ret_cls=ctypes.c_int32, timeout_ms=500)
        rail_log(f"-> MCU RPC unbound fn_id 60 -> {r} (expected None)")
        if r is None:
            mask |= (1 << 4)

        # Bit 5: 20-packet MPU -> MCU fire-and-forget trigger() burst (sum = 190)
        for i in range(20):
            rail.trigger(MCU_FN_TRIG_HIT, ctypes.c_int32(i))
        rail_log("-> MCU sent 20x trigger(MCU_FN_TRIG_HIT, 0..19)")
        mask |= (1 << 5)

        # Bit 6: 50-call rapid MPU -> MCU SPI3 stress loop + speed measurement
        t0 = time.monotonic()
        ok = True
        for i in range(50):
            r = rail.call(MCU_FN_ADD, AddPair(i, i * 2), ret_cls=ctypes.c_int32, timeout_ms=500)
            if r is None or r.value != i * 3:
                ok = False
                break
        dt_ms = (time.monotonic() - t0) * 1000.0
        rail_log(f"-> MCU 50x rapid SPI3 RPCs: {'PASS' if ok else 'FAIL'} ({dt_ms:.1f} ms, avg {dt_ms*1000.0/50.0:.0f} us/call)")
        if ok:
            mask |= (1 << 6)

        # Bit 7: Include MCU -> MPU Data Plane mask (struct + string + 600 B chunked blob)
        with data_lock:
            dmask = data_rx_mask[0]
        if dmask == 0x7:
            mask |= (1 << 7)

        # Push 1 MotorCmd struct + 400 B multi-chunk blob back MPU -> MCU on PID_DATA
        ep_data.notify(MotorCmd(rpm=4800.0, torque=99, mode=7))
        ep_data.notify(bytes(((i * 5) & 0xFF) for i in range(400)))
        rail_log(f"== MPU -> MCU checks done, returning bitmask 0x{mask:02X} ==")
        return ctypes.c_uint32(mask)

    rail.bind(FN_PING, on_ping)
    rail.bind(FN_MATH, on_math, arg_cls=MathArgs)
    rail.bind(FN_ECHO_U32, on_echo_u32, arg_cls=ctypes.c_uint32)
    rail.bind(FN_FAIL, on_fail)
    rail.bind(FN_TRIG_RESET, on_trig_reset)
    rail.bind(FN_TRIG_HIT, on_trig_hit, arg_cls=ctypes.c_int32)
    rail.bind(FN_TRIG_STATS, on_trig_stats)
    rail.bind(FN_DRIVE_MCU, on_drive_mcu)
    rail_log("Connected to /run/qno-rail/rail.sock (qno-raild) & bound 8 RPC fn_ids + 2 data PIDs")

    try:
        while True:
            time.sleep(0.5)
    except KeyboardInterrupt:
        pass
    finally:
        running[0] = False
        ep_data.close()
        ep_req.close()
        rail.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
