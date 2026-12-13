#!/usr/bin/env python3
"""Zero-dependency MessagePack-RPC peer for QNO-OS Bridge hardware tests.

Connects to /var/run/arduino-router.sock on the UNO Q Linux MPU, exposes
peer/* RPC methods for the STM32 to call, and drives full-duplex MPU -> MCU
calls back into the STM32's mcu/* methods.
"""

import ctypes
import hashlib
import math
import socket
import struct
import sys
import threading
import time

try:
    from qno_rail import RailClient
except Exception:
    RailClient = None

SOCK_PATH = "/var/run/arduino-router.sock"


# ---- Minimal pure-Python MessagePack codec (zero external deps) ----

def mp_pack(obj) -> bytes:
    if obj is None:
        return b"\xc0"
    if isinstance(obj, bool):
        return b"\xc3" if obj else b"\xc2"
    if isinstance(obj, int):
        if 0 <= obj <= 0x7F:
            return bytes([obj])
        if -32 <= obj < 0:
            return struct.pack("b", obj)
        if 0 <= obj <= 0xFF:
            return b"\xcc" + struct.pack(">B", obj)
        if 0 <= obj <= 0xFFFF:
            return b"\xcd" + struct.pack(">H", obj)
        if 0 <= obj <= 0xFFFFFFFF:
            return b"\xce" + struct.pack(">I", obj)
        if 0 <= obj <= 0xFFFFFFFFFFFFFFFF:
            return b"\xcf" + struct.pack(">Q", obj)
        if -128 <= obj < 0:
            return b"\xd0" + struct.pack(">b", obj)
        if -32768 <= obj < 0:
            return b"\xd1" + struct.pack(">h", obj)
        if -2147483648 <= obj < 0:
            return b"\xd2" + struct.pack(">i", obj)
        return b"\xd3" + struct.pack(">q", obj)
    if isinstance(obj, float):
        return b"\xcb" + struct.pack(">d", obj)
    if isinstance(obj, str):
        b = obj.encode("utf-8")
        n = len(b)
        if n <= 31:
            return bytes([0xA0 | n]) + b
        if n <= 0xFF:
            return b"\xd9" + struct.pack(">B", n) + b
        if n <= 0xFFFF:
            return b"\xda" + struct.pack(">H", n) + b
        return b"\xdb" + struct.pack(">I", n) + b
    if isinstance(obj, (bytes, bytearray)):
        n = len(obj)
        if n <= 0xFF:
            return b"\xc4" + struct.pack(">B", n) + bytes(obj)
        if n <= 0xFFFF:
            return b"\xc5" + struct.pack(">H", n) + bytes(obj)
        return b"\xc6" + struct.pack(">I", n) + bytes(obj)
    if isinstance(obj, (list, tuple)):
        n = len(obj)
        if n <= 15:
            hdr = bytes([0x90 | n])
        elif n <= 0xFFFF:
            hdr = b"\xdc" + struct.pack(">H", n)
        else:
            hdr = b"\xdd" + struct.pack(">I", n)
        return hdr + b"".join(mp_pack(x) for x in obj)
    if isinstance(obj, dict):
        n = len(obj)
        if n <= 15:
            hdr = bytes([0x80 | n])
        elif n <= 0xFFFF:
            hdr = b"\xde" + struct.pack(">H", n)
        else:
            hdr = b"\xdf" + struct.pack(">I", n)
        return hdr + b"".join(mp_pack(k) + mp_pack(v) for k, v in obj.items())
    raise TypeError(f"Unsupported type: {type(obj)}")


class IncompleteError(Exception):
    pass


def mp_unpack_one(buf: memoryview, pos: int = 0):
    n = len(buf)
    if pos >= n:
        raise IncompleteError()
    tag = buf[pos]
    pos += 1

    if tag <= 0x7F:
        return tag, pos
    if tag >= 0xE0:
        return tag - 256, pos
    if 0xA0 <= tag <= 0xBF:
        ln = tag & 0x1F
        if pos + ln > n:
            raise IncompleteError()
        return bytes(buf[pos:pos + ln]).decode("utf-8", errors="replace"), pos + ln
    if 0x90 <= tag <= 0x9F:
        cnt = tag & 0x0F
        out = []
        for _ in range(cnt):
            v, pos = mp_unpack_one(buf, pos)
            out.append(v)
        return out, pos
    if 0x80 <= tag <= 0x8F:
        cnt = tag & 0x0F
        out = {}
        for _ in range(cnt):
            k, pos = mp_unpack_one(buf, pos)
            v, pos = mp_unpack_one(buf, pos)
            out[k] = v
        return out, pos
    if tag == 0xC0:
        return None, pos
    if tag == 0xC2:
        return False, pos
    if tag == 0xC3:
        return True, pos
    if tag in (0xC4, 0xC5, 0xC6):
        fmt = {0xC4: ">B", 0xC5: ">H", 0xC6: ">I"}[tag]
        sz = struct.calcsize(fmt)
        if pos + sz > n:
            raise IncompleteError()
        ln = struct.unpack_from(fmt, buf, pos)[0]
        pos += sz
        if pos + ln > n:
            raise IncompleteError()
        return bytes(buf[pos:pos + ln]), pos + ln
    if tag in (0xD9, 0xDA, 0xDB):
        fmt = {0xD9: ">B", 0xDA: ">H", 0xDB: ">I"}[tag]
        sz = struct.calcsize(fmt)
        if pos + sz > n:
            raise IncompleteError()
        ln = struct.unpack_from(fmt, buf, pos)[0]
        pos += sz
        if pos + ln > n:
            raise IncompleteError()
        return bytes(buf[pos:pos + ln]).decode("utf-8", errors="replace"), pos + ln
    if tag == 0xCA:
        if pos + 4 > n:
            raise IncompleteError()
        return struct.unpack_from(">f", buf, pos)[0], pos + 4
    if tag == 0xCB:
        if pos + 8 > n:
            raise IncompleteError()
        return struct.unpack_from(">d", buf, pos)[0], pos + 8
    if tag in (0xCC, 0xCD, 0xCE, 0xCF, 0xD0, 0xD1, 0xD2, 0xD3):
        fmt = {
            0xCC: ">B", 0xCD: ">H", 0xCE: ">I", 0xCF: ">Q",
            0xD0: ">b", 0xD1: ">h", 0xD2: ">i", 0xD3: ">q",
        }[tag]
        sz = struct.calcsize(fmt)
        if pos + sz > n:
            raise IncompleteError()
        return struct.unpack_from(fmt, buf, pos)[0], pos + sz
    if tag in (0xDC, 0xDD):
        fmt = ">H" if tag == 0xDC else ">I"
        sz = struct.calcsize(fmt)
        if pos + sz > n:
            raise IncompleteError()
        cnt = struct.unpack_from(fmt, buf, pos)[0]
        pos += sz
        out = []
        for _ in range(cnt):
            v, pos = mp_unpack_one(buf, pos)
            out.append(v)
        return out, pos
    if tag in (0xDE, 0xDF):
        fmt = ">H" if tag == 0xDE else ">I"
        sz = struct.calcsize(fmt)
        if pos + sz > n:
            raise IncompleteError()
        cnt = struct.unpack_from(fmt, buf, pos)[0]
        pos += sz
        out = {}
        for _ in range(cnt):
            k, pos = mp_unpack_one(buf, pos)
            v, pos = mp_unpack_one(buf, pos)
            out[k] = v
        return out, pos
    raise ValueError(f"Unsupported MsgPack tag: 0x{tag:02x}")


# ---- Full-duplex arduino-router RPC client ----

class RouterPeer:
    def __init__(self, sock_path: str):
        self.sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self.sock.connect(sock_path)
        self.tx_lock = threading.Lock()
        self.pending_lock = threading.Lock()
        self.pending = {}
        self.next_id = 1
        self.handlers = {}
        self.running = True
        self.notify_lock = threading.Lock()
        self.notify_count = 0
        self.notify_sum = 0

        self.rx_thread = threading.Thread(target=self._rx_loop, daemon=True)
        self.rx_thread.start()

    def _send(self, msg):
        data = mp_pack(msg)
        with self.tx_lock:
            self.sock.sendall(data)

    def call(self, method: str, *args, timeout: float = 2.0):
        with self.pending_lock:
            msgid = self.next_id
            self.next_id += 1
            ev = threading.Event()
            slot = {"ev": ev, "err": None, "res": None}
            self.pending[msgid] = slot
        self._send([0, msgid, method, list(args)])
        if not ev.wait(timeout):
            with self.pending_lock:
                self.pending.pop(msgid, None)
            raise TimeoutError(f"RPC timeout: {method}")
        if slot["err"] is not None:
            raise RuntimeError(f"RPC error ({method}): {slot['err']}")
        return slot["res"]

    def notify(self, method: str, *args):
        self._send([2, method, list(args)])

    def provide(self, method: str, fn):
        self.handlers[method] = fn
        self.call("$/register", method)

    def _dispatch_request(self, msgid, method, params):
        fn = self.handlers.get(method)
        if fn is None:
            self._send([1, msgid, "method not found", None])
            return
        try:
            res = fn(*params)
            self._send([1, msgid, None, res])
        except Exception as exc:
            self._send([1, msgid, str(exc), None])

    def _dispatch_notification(self, method, params):
        fn = self.handlers.get(method)
        if fn is not None:
            try:
                fn(*params)
            except Exception:
                pass

    def _rx_loop(self):
        buf = bytearray()
        while self.running:
            try:
                chunk = self.sock.recv(4096)
            except OSError:
                break
            if not chunk:
                break
            buf.extend(chunk)
            while buf:
                try:
                    msg, consumed = mp_unpack_one(memoryview(buf), 0)
                except IncompleteError:
                    break
                del buf[:consumed]
                if not isinstance(msg, list) or len(msg) < 3:
                    continue
                mtype = msg[0]
                if mtype == 1 and len(msg) == 4:
                    _, msgid, err, res = msg
                    with self.pending_lock:
                        slot = self.pending.pop(msgid, None)
                    if slot is not None:
                        slot["err"] = err
                        slot["res"] = res
                        slot["ev"].set()
                elif mtype == 0 and len(msg) == 4:
                    _, msgid, method, params = msg
                    threading.Thread(
                        target=self._dispatch_request,
                        args=(msgid, method, params if isinstance(params, list) else []),
                        daemon=True,
                    ).start()
                elif mtype == 2 and len(msg) == 3:
                    _, method, params = msg
                    self._dispatch_notification(method, params if isinstance(params, list) else [])

    def close(self):
        self.running = False
        try:
            self.sock.close()
        except OSError:
            pass


def peer_log(msg: str):
    print(f"\033[36m[LINUX PEER]\033[0m {msg}", flush=True)


def main():
    peer = RouterPeer(SOCK_PATH)
    echo_lock = threading.Lock()
    echo_count = [0]

    def on_ping():
        peer_log("<- MCU called peer/ping() -> 1337")
        return 1337

    def on_math(a, b, c, flag):
        res = float(a + b * c) if flag else -1.0
        peer_log(f"<- MCU called peer/math({a}, {b}, {c}, {flag}) -> {res}")
        return res

    def on_reverse(s):
        res = str(s)[::-1]
        peer_log(f"<- MCU called peer/reverse({s!r}) -> {res!r}")
        return res

    def on_echo_u32(v):
        with echo_lock:
            echo_count[0] += 1
            c = echo_count[0]
        if c == 50:
            peer_log("<- MCU peer/echo_u32: handled 50 sync throughput calls")
        elif c == 90:
            peer_log("<- MCU peer/echo_u32: handled 90 total calls (+40 concurrent FreeRTOS worker calls)")
        return int(v)

    def on_fail():
        peer_log("<- MCU called peer/fail() -> raising intentional RPC error")
        raise RuntimeError("intentional peer failure")

    def on_notify_reset():
        with peer.notify_lock:
            peer.notify_count = 0
            peer.notify_sum = 0
        return True

    def on_notify_sink(v):
        with peer.notify_lock:
            peer.notify_count += 1
            peer.notify_sum += int(v)

    def on_get_notify_stats():
        with peer.notify_lock:
            cnt, total = peer.notify_count, peer.notify_sum
        peer_log(f"<- MCU notify burst stats: received={cnt}, sum={total}")
        return [cnt, total]

    def on_drive_mcu_tests():
        """Run 10 live MPU -> MCU RPC checks against the STM32 and return bitmask."""
        peer_log("== Starting full-duplex MPU -> MCU RPC checks ==")
        mask = 0

        # Bit 0: Free function mcu/add(19, 23) == 42
        try:
            r = peer.call("mcu/add", 19, 23)
            peer_log(f"-> MCU mcu/add(19, 23) = {r}")
            if r == 42:
                mask |= (1 << 0)
        except Exception as e:
            peer_log(f"-> MCU mcu/add FAILED: {e}")

        # Bit 1: Captureless lambda with 3x Python float64 -> MCU float32
        try:
            val = peer.call("mcu/fma", 2.5, 4.0, 1.25)
            peer_log(f"-> MCU mcu/fma(2.5, 4.0, 1.25) = {val:.4f}")
            if isinstance(val, (int, float)) and math.isclose(val, 11.25, rel_tol=1e-4):
                mask |= (1 << 1)
        except Exception as e:
            peer_log(f"-> MCU mcu/fma FAILED: {e}")

        # Bit 2: String argument mcu/str_len("QNO-OS-Bridge") == 13
        try:
            r = peer.call("mcu/str_len", "QNO-OS-Bridge")
            peer_log(f"-> MCU mcu/str_len('QNO-OS-Bridge') = {r}")
            if r == 13:
                mask |= (1 << 2)
        except Exception as e:
            peer_log(f"-> MCU mcu/str_len FAILED: {e}")

        # Bit 3: Live STM32 hardware ADC1 A2 conversion via RPC
        try:
            adc = peer.call("mcu/adc_a2")
            peer_log(f"-> MCU mcu/adc_a2() = {adc} / 16383")
            if isinstance(adc, int) and 0 <= adc <= 16383:
                mask |= (1 << 3)
        except Exception as e:
            peer_log(f"-> MCU mcu/adc_a2 FAILED: {e}")

        # Bit 4: MCU prints via printf() inside RPC callback without deadlocking
        try:
            r = peer.call("mcu/cb_print", 21)
            peer_log(f"-> MCU mcu/cb_print(21) = {r}")
            if r == 42:
                mask |= (1 << 4)
        except Exception as e:
            peer_log(f"-> MCU mcu/cb_print FAILED: {e}")

        # Bit 5: RawHandler custom MsgPack array return [v * 10, v > 0]
        try:
            res = peer.call("mcu/raw_stats", 10)
            peer_log(f"-> MCU mcu/raw_stats(10) = {res}")
            if res == [100, True]:
                mask |= (1 << 5)
        except Exception as e:
            peer_log(f"-> MCU mcu/raw_stats FAILED: {e}")

        # Bit 6: Calling unknown MCU method cleanly returns an RPC error
        try:
            peer.call("mcu/does_not_exist", 1)
            peer_log("-> MCU mcu/does_not_exist unexpectedly succeeded")
        except RuntimeError as e:
            peer_log(f"-> MCU mcu/does_not_exist(1) -> expected error ({e})")
            mask |= (1 << 6)
        except Exception as e:
            peer_log(f"-> MCU mcu/does_not_exist FAILED: {e}")

        # Bit 7: Wrong argument count cleanly returns an RPC error ("handler error")
        try:
            peer.call("mcu/add", 1)
            peer_log("-> MCU mcu/add(1) unexpectedly succeeded")
        except RuntimeError as e:
            peer_log(f"-> MCU mcu/add(1) -> expected error ({e})")
            mask |= (1 << 7)
        except Exception as e:
            peer_log(f"-> MCU mcu/add(1) FAILED: {e}")

        # Bit 8: 20-packet MPU -> MCU fire-and-forget notification burst (sum = 190)
        try:
            for i in range(20):
                peer.notify("mcu/notify_hit", i)
            peer_log("-> MCU sent 20x notify('mcu/notify_hit', 0..19)")
            mask |= (1 << 8)
        except Exception as e:
            peer_log(f"-> MCU notify burst FAILED: {e}")

        # Bit 9: 25-call sustained MPU -> MCU stress loop
        try:
            t0 = time.monotonic()
            ok = True
            for i in range(25):
                if peer.call("mcu/add", i, i * 2) != i * 3:
                    ok = False
                    break
            dt_ms = (time.monotonic() - t0) * 1000.0
            peer_log(f"-> MCU 25x rapid stress mcu/add(i, 2*i): {'PASS' if ok else 'FAIL'} ({dt_ms:.1f} ms)")
            if ok:
                mask |= (1 << 9)
        except Exception as e:
            peer_log(f"-> MCU stress loop FAILED: {e}")

        peer_log(f"== MPU -> MCU checks done, returning bitmask 0x{mask:03X} ==")
        return mask

    # Figure-8 cross-bus relay: STM32 -> LPUART1 Bridge -> bridge_peer.py -> 12 MHz SPI3 Rail -> STM32!
    rail_client_holder = [None]
    rail_lock = threading.Lock()

    class Fig8Packet(ctypes.Structure):
        _pack_ = 1
        _fields_ = [("seed", ctypes.c_uint32), ("value", ctypes.c_uint32)]

    def on_fig8_to_rail(seed, value):
        if RailClient is None:
            raise RuntimeError("qno_rail not installed")
        with rail_lock:
            if rail_client_holder[0] is None:
                rail_client_holder[0] = RailClient()
            rc = rail_client_holder[0]
        xformed = ((int(value) ^ 0xA5A55A5A) + int(seed) * 37) & 0xFFFFFFFF
        pkt = Fig8Packet(seed=int(seed) & 0xFFFFFFFF, value=xformed)
        reply = rc.call(30, pkt, ret_cls=ctypes.c_uint32, timeout_ms=1000)
        if reply is None:
            raise RuntimeError("SPI3 Rail MCU_FN_FIG8_RAIL failed")
        return int(reply.value)

    def on_poly_eval(x, a, b, c):
        return (int(a) * int(x) * int(x) + int(b) * int(x) + int(c)) & 0xFFFFFFFF

    def on_sha256_tag(text):
        dig = hashlib.sha256(str(text).encode("utf-8")).digest()
        return struct.unpack_from(">I", dig, 0)[0]

    peer.provide("peer/ping", on_ping)
    peer.provide("peer/math", on_math)
    peer.provide("peer/reverse", on_reverse)
    peer.provide("peer/echo_u32", on_echo_u32)
    peer.provide("peer/fail", on_fail)
    peer.provide("peer/notify_reset", on_notify_reset)
    peer.provide("peer/notify_sink", on_notify_sink)
    peer.provide("peer/get_notify_stats", on_get_notify_stats)
    peer.provide("peer/drive_mcu_tests", on_drive_mcu_tests)
    peer.provide("peer/fig8_to_rail", on_fig8_to_rail)
    peer.provide("peer/poly_eval", on_poly_eval)
    peer.provide("peer/sha256_tag", on_sha256_tag)
    peer_log("Connected to /var/run/arduino-router.sock & registered 12 peer/* RPC methods")

    try:
        while True:
            time.sleep(0.5)
    except KeyboardInterrupt:
        pass
    finally:
        peer.close()


if __name__ == "__main__":
    sys.exit(main() or 0)
