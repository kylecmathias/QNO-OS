#!/usr/bin/env python3
"""Live Linux-side QNO::Rail hardware test peer using the installed qno_rail library."""

import ctypes
import hashlib
import math
import socket
import struct
import sys
import threading
import time

from qno_rail import RailClient


def fnv1a_32(data: bytes) -> int:
    h = 0x811C9DC5
    for b in data:
        h = ((h ^ b) * 0x01000193) & 0xFFFFFFFF
    return h


def _mp_pack_uint(v: int) -> bytes:
    if v <= 0x7F:
        return bytes([v])
    if v <= 0xFF:
        return b"\xcc" + struct.pack(">B", v)
    if v <= 0xFFFF:
        return b"\xcd" + struct.pack(">H", v)
    return b"\xce" + struct.pack(">I", v)


def _bridge_call_u32(method: str, a: int, b: int) -> int:
    """Minimal one-shot MsgPack-RPC call over /var/run/arduino-router.sock for Figure-8 cross-bus tests."""
    mbytes = method.encode("utf-8")
    mhdr = bytes([0xA0 | len(mbytes)]) if len(mbytes) <= 31 else (b"\xd9" + bytes([len(mbytes)]))
    # [0, 1, method, [a, b]]
    pkt = b"\x94\x00\x01" + mhdr + mbytes + b"\x92" + _mp_pack_uint(a & 0xFFFFFFFF) + _mp_pack_uint(b & 0xFFFFFFFF)
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as s:
        s.settimeout(2.0)
        s.connect("/var/run/arduino-router.sock")
        s.sendall(pkt)
        resp = bytearray()
        while len(resp) < 5:
            chunk = s.recv(256)
            if not chunk:
                break
            resp.extend(chunk)
        if len(resp) < 5 or resp[0] != 0x94 or resp[3] != 0xC0:
            raise RuntimeError(f"Unexpected Bridge response: {resp.hex()}")
        tag = resp[4]
        need_extra = {0xCC: 1, 0xCD: 2, 0xCE: 4, 0xCF: 8, 0xD0: 1, 0xD1: 2, 0xD2: 4, 0xD3: 8}.get(tag, 0)
        while len(resp) < 5 + need_extra:
            chunk = s.recv(256)
            if not chunk:
                break
            resp.extend(chunk)
    if tag <= 0x7F:
        return tag
    if tag == 0xCC:
        return resp[5]
    if tag == 0xCD:
        return struct.unpack_from(">H", resp, 5)[0]
    if tag == 0xCE:
        return struct.unpack_from(">I", resp, 5)[0]
    if tag == 0xCF:
        return struct.unpack_from(">Q", resp, 5)[0] & 0xFFFFFFFF
    if tag == 0xD2:
        return struct.unpack_from(">i", resp, 5)[0] & 0xFFFFFFFF
    if tag == 0xD3:
        return struct.unpack_from(">q", resp, 5)[0] & 0xFFFFFFFF
    raise RuntimeError(f"Unsupported MsgPack reply tag: 0x{tag:02x}")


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


class Fig8Packet(ctypes.Structure):
    _pack_ = 1
    _fields_ = [("seed", ctypes.c_uint32), ("value", ctypes.c_uint32)]


class ChaosPacket(ctypes.Structure):
    _pack_ = 1
    _fields_ = [("seq", ctypes.c_uint32), ("seed", ctypes.c_uint32), ("checksum", ctypes.c_uint32)]


class StormResult(ctypes.Structure):
    _pack_ = 1
    _fields_ = [
        ("ok_mask", ctypes.c_uint32),
        ("rpc_done", ctypes.c_uint32),
        ("data_done", ctypes.c_uint32),
        ("blobs_done", ctypes.c_uint32),
    ]


class Sha256Digest(ctypes.Structure):
    _pack_ = 1
    _fields_ = [("bytes", ctypes.c_uint8 * 32)]


class MultiPidPacket(ctypes.Structure):
    _pack_ = 1
    _fields_ = [("pid_idx", ctypes.c_uint16), ("seq", ctypes.c_uint16), ("magic", ctypes.c_uint32)]


# Shared PIDs and RPC fn_ids matching Tests/Hardware/hw_test_rail.cpp, hw_test_concurrency.cpp & hw_test_dualbus.cpp
PID_DATA = 10
PID_REQ = 12
PID_CHAOS = 25
PID_BLOB_RX = 26
PID_BLOB_TX = 27
PID_APOC_BANK2 = 35
PID_FANOUT_BASE = 40

FN_PING = 1
FN_MATH = 2
FN_ECHO_U32 = 3
FN_FAIL = 4
FN_TRIG_RESET = 5
FN_TRIG_HIT = 6
FN_TRIG_STATS = 7
FN_DRIVE_MCU = 8

FN_FIG8_TO_BRIDGE = 20
FN_START_STORM = 21
FN_GET_STORM_RESULT = 22
FN_GET_TX_BLOB_HASH = 23
FN_BANK2_RESET = 24
FN_BANK2_GET_SHA = 25
FN_SWEEP_VTABLE32 = 26
FN_FANOUT_8_PIDS = 27

MCU_FN_ADD = 10
MCU_FN_FMA = 11
MCU_FN_ADC_A2 = 12
MCU_FN_DEFERRED = 13
MCU_FN_TRIG_HIT = 14
MCU_FN_CHAOS_HASH = 31
MCU_FN_CHAOS_DEF = 32
MCU_FN_GET_RX_BLOB_HASH = 33


def main() -> int:
    rail = RailClient()
    ep_data = rail.endpoint(PID_DATA)
    ep_req = rail.endpoint(PID_REQ)
    ep_blob_tx = rail.endpoint(PID_BLOB_TX)
    ep_bank2 = rail.endpoint(PID_APOC_BANK2)

    trig_lock = threading.Lock()
    trig_count = [0]
    trig_sum = [0]
    echo_lock = threading.Lock()
    echo_count = [0]
    data_lock = threading.Lock()
    data_rx_mask = [0]
    tx_blob_lock = threading.Lock()
    tx_blob_hashes = []
    bank2_cv = threading.Condition()
    bank2_digests = []

    # Background thread receiving MCU -> MPU Data Plane packets on PID_DATA, PID_REQ, PID_BLOB_TX & PID_APOC_BANK2
    running = [True]

    def bank2_listener():
        while running[0]:
            msg = ep_bank2.wait(timeout_ms=100)
            if msg is not None and isinstance(msg, bytes):
                dig = hashlib.sha256(msg).digest()
                with bank2_cv:
                    bank2_digests.append(dig)
                    bank2_cv.notify_all()

    def blob_tx_listener():
        while running[0]:
            msg = ep_blob_tx.wait(timeout_ms=100)
            if msg is not None and isinstance(msg, bytes):
                h = fnv1a_32(msg)
                with tx_blob_lock:
                    tx_blob_hashes.append((len(msg), h))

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
    t_blob = threading.Thread(target=blob_tx_listener, daemon=True)
    t_bank2 = threading.Thread(target=bank2_listener, daemon=True)
    t_data.start()
    t_req.start()
    t_blob.start()
    t_bank2.start()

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

    # Reverse Figure-8: STM32 -> 12 MHz SPI3 Rail -> rail_peer.py -> LPUART1 Bridge -> STM32!
    def on_fig8_to_bridge(pkt: Fig8Packet):
        xformed = ((pkt.value ^ 0x5A5AA5A5) + pkt.seed * 53) & 0xFFFFFFFF
        res = _bridge_call_u32("mcu/fig8_bridge", pkt.seed, xformed)
        return ctypes.c_uint32(res)

    # 3-thread concurrent Linux load driver
    storm_lock = threading.Lock()
    storm_threads = []
    storm_state = {"mask": 0, "rpc": 0, "data": 0, "blobs": 0, "done": False}

    def on_start_storm():
        with tx_blob_lock:
            tx_blob_hashes.clear()
        with storm_lock:
            storm_state.update({"mask": 0, "rpc": 0, "data": 0, "blobs": 0, "done": False})
            storm_threads.clear()

        rail_log("== Starting 3-thread concurrent Linux load test ==")

        def worker_rpcs():
            ok_cnt = 0
            for i in range(60):
                seed = (0x13579BDF ^ (i * 0x9E3779B9)) & 0xFFFFFFFF
                fn = MCU_FN_CHAOS_HASH if (i % 3 != 0) else MCU_FN_CHAOS_DEF
                r = rail.call(fn, ctypes.c_uint32(seed), ret_cls=ctypes.c_uint32, timeout_ms=1500)
                exp = ((seed ^ 0x55AA55AA) * 0x01000193) & 0xFFFFFFFF if fn == MCU_FN_CHAOS_HASH else (((seed + 1337) ^ 0xCAFEBABE) & 0xFFFFFFFF)
                if r is not None and r.value == exp:
                    ok_cnt += 1
            with storm_lock:
                storm_state["rpc"] = ok_cnt
                if ok_cnt == 60:
                    storm_state["mask"] |= (1 << 0)

        def worker_data_transmit():
            ok_cnt = 0
            for i in range(20):
                seed = (0x2468ACE0 + i * 97) & 0xFFFFFFFF
                req = ChaosPacket(seq=i, seed=seed, checksum=(i ^ seed) & 0xFFFFFFFF)
                rep = rail.transmit(PID_CHAOS, req, res_cls=ChaosPacket, timeout_ms=1500)
                exp_ck = ((seed ^ 0xDEAD1337) + i * 17) & 0xFFFFFFFF
                if rep is not None and rep.seq == i and rep.checksum == exp_ck:
                    ok_cnt += 1
            with storm_lock:
                storm_state["data"] = ok_cnt
                if ok_cnt == 20:
                    storm_state["mask"] |= (1 << 1)

        def worker_blobs():
            ok_cnt = 0
            for bidx in range(4):
                blob = bytes(((bidx * 73 + j * 13 + (j >> 2)) & 0xFF) for j in range(1024))
                expected_h = fnv1a_32(blob)
                if not rail.notify(PID_BLOB_RX, blob):
                    continue
                # Poll STM32 for computed FNV-1a hash of this 1,024 B (5-chunk!) blob
                matched = False
                for _ in range(30):
                    time.sleep(0.025)
                    r = rail.call(MCU_FN_GET_RX_BLOB_HASH, ctypes.c_uint32(bidx), ret_cls=ctypes.c_uint32, timeout_ms=1000)
                    if r is not None and r.value == expected_h:
                        matched = True
                        break
                if matched:
                    ok_cnt += 1
            with storm_lock:
                storm_state["blobs"] = ok_cnt
                if ok_cnt == 4:
                    storm_state["mask"] |= (1 << 2)

        t1 = threading.Thread(target=worker_rpcs, daemon=True)
        t2 = threading.Thread(target=worker_data_transmit, daemon=True)
        t3 = threading.Thread(target=worker_blobs, daemon=True)
        with storm_lock:
            storm_threads.extend([t1, t2, t3])
        t1.start()
        t2.start()
        t3.start()
        return ctypes.c_uint8(1)

    def on_get_storm_result():
        with storm_lock:
            ts = list(storm_threads)
        for t in ts:
            t.join(timeout=8.0)
        with storm_lock:
            res = StormResult(
                ok_mask=storm_state["mask"],
                rpc_done=storm_state["rpc"],
                data_done=storm_state["data"],
                blobs_done=storm_state["blobs"],
            )
        rail_log(f"== Linux concurrent load done: mask=0x{res.ok_mask:X} (rpcs={res.rpc_done}/60, data={res.data_done}/20, 1KB_blobs={res.blobs_done}/4) ==")
        return res

    def on_get_tx_blob_hash(idx: ctypes.c_uint32):
        with tx_blob_lock:
            if idx.value < len(tx_blob_hashes):
                return ctypes.c_uint32(tx_blob_hashes[idx.value][1])
        return ctypes.c_uint32(0)

    def on_bank2_reset():
        with bank2_cv:
            bank2_digests.clear()
        return ctypes.c_uint8(1)

    def on_bank2_get_sha(idx: ctypes.c_uint32):
        target = idx.value
        deadline = time.monotonic() + 1.5
        dig = b"\x00" * 32
        with bank2_cv:
            while len(bank2_digests) <= target:
                rem = deadline - time.monotonic()
                if rem <= 0:
                    break
                bank2_cv.wait(timeout=rem)
            if len(bank2_digests) > target:
                dig = bank2_digests[target]
        if target == 63:
            rail_log("<- MCU Bank-2 Flash Stream: computed OpenSSL SHA-256 on all 64 x 1KB (64 KB) SPI3 blobs")
        out = Sha256Digest()
        for i in range(32):
            out.bytes[i] = dig[i]
        return out

    def on_sweep_vtable32():
        mask = 0
        for k in range(32):
            fn_id = 32 + k
            seed = (0x11223344 + k * 0x01010101) & 0xFFFFFFFF
            exp = ((seed ^ (0xA5000000 | (fn_id << 8) | k)) + (fn_id * 131)) & 0xFFFFFFFF
            r = rail.call(fn_id, ctypes.c_uint32(seed), ret_cls=ctypes.c_uint32, timeout_ms=1000)
            if r is not None and r.value == exp:
                mask |= (1 << k)
        rail_log(f"-> MCU 32-Slot VTable Saturation Sweep (fn 32..63): mask=0x{mask:08X}")
        return ctypes.c_uint32(mask)

    def on_fanout_8_pids():
        sent = 0
        for seq in range(4):
            for p in range(8):
                pid = PID_FANOUT_BASE + p
                magic = (0xCAFE0000 | (p << 8) | seq) & 0xFFFFFFFF
                if rail.notify(pid, MultiPidPacket(pid_idx=p, seq=seq, magic=magic)):
                    sent += 1
        rail_log(f"-> MCU 8-PID Fan-out Matrix: sent {sent}/32 interleaved frames across PIDs 40..47")
        return ctypes.c_uint32(sent)

    rail.bind(FN_PING, on_ping)
    rail.bind(FN_MATH, on_math, arg_cls=MathArgs)
    rail.bind(FN_ECHO_U32, on_echo_u32, arg_cls=ctypes.c_uint32)
    rail.bind(FN_FAIL, on_fail)
    rail.bind(FN_TRIG_RESET, on_trig_reset)
    rail.bind(FN_TRIG_HIT, on_trig_hit, arg_cls=ctypes.c_int32)
    rail.bind(FN_TRIG_STATS, on_trig_stats)
    rail.bind(FN_DRIVE_MCU, on_drive_mcu)
    rail.bind(FN_FIG8_TO_BRIDGE, on_fig8_to_bridge, arg_cls=Fig8Packet)
    rail.bind(FN_START_STORM, on_start_storm)
    rail.bind(FN_GET_STORM_RESULT, on_get_storm_result)
    rail.bind(FN_GET_TX_BLOB_HASH, on_get_tx_blob_hash, arg_cls=ctypes.c_uint32)
    rail.bind(FN_BANK2_RESET, on_bank2_reset)
    rail.bind(FN_BANK2_GET_SHA, on_bank2_get_sha, arg_cls=ctypes.c_uint32)
    rail.bind(FN_SWEEP_VTABLE32, on_sweep_vtable32)
    rail.bind(FN_FANOUT_8_PIDS, on_fanout_8_pids)
    rail_log("Connected to /run/qno-rail/rail.sock (qno-raild) & bound 16 RPC fn_ids + 4 data PIDs")

    try:
        while True:
            time.sleep(0.5)
    except KeyboardInterrupt:
        pass
    finally:
        running[0] = False
        ep_data.close()
        ep_req.close()
        ep_blob_tx.close()
        ep_bank2.close()
        rail.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
