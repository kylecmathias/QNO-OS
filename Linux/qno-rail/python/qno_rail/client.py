"""Pythonic QNO::Rail Data Plane and O(1) RPC Plane client."""

import ctypes
from typing import Any, Callable, Optional, Tuple, Type

from ._native import (
    DEFAULT_SOCK_PATH,
    FLAG_NONE,
    FLAG_STRING,
    QnoRailCallToken,
    QnoRailMeta,
    RPC_CB_TYPE,
    get_lib,
)


def _to_bytes_and_flags(data: Any, flags: int = FLAG_NONE) -> Tuple[bytes, int]:
    if data is None:
        return b"", flags
    if isinstance(data, str):
        return data.encode("utf-8"), flags | FLAG_STRING
    if isinstance(data, (bytes, bytearray, memoryview)):
        return bytes(data), flags
    if isinstance(data, ctypes._SimpleCData) or isinstance(data, ctypes.Structure) or isinstance(data, ctypes.Array):
        return bytes(data), flags
    raise TypeError(f"Unsupported Rail payload type: {type(data)}")


def _from_bytes(raw: bytes, cls: Optional[Type] = None, flags: int = 0) -> Any:
    if cls is None:
        if (flags & FLAG_STRING) != 0:
            return raw.decode("utf-8", errors="replace")
        return raw
    if cls is str:
        return raw.decode("utf-8", errors="replace")
    if cls is bytes:
        return raw
    if issubclass(cls, (ctypes._SimpleCData, ctypes.Structure, ctypes.Array)):
        if len(raw) != ctypes.sizeof(cls):
            raise ValueError(f"Payload length {len(raw)} != sizeof({cls.__name__}) ({ctypes.sizeof(cls)})")
        return cls.from_buffer_copy(raw)
    raise TypeError(f"Unsupported decode class: {cls}")


class CallToken:
    def __init__(self, raw_token: QnoRailCallToken):
        self._raw = raw_token

    @property
    def valid(self) -> bool:
        return self._raw.slot >= 0

    @property
    def fn_id(self) -> int:
        return int(self._raw.fn_id)

    @property
    def seq(self) -> int:
        return int(self._raw.seq)


class Endpoint:
    def __init__(self, client: "RailClient", pid: int):
        self._client = client
        self._pid = int(pid)
        self._open = False
        if not client._lib.qno_rail_subscribe(client._handle, self._pid):
            raise RuntimeError(f"Failed to subscribe to Rail pid {self._pid} (duplicate or daemon error)")
        self._open = True

    def close(self) -> None:
        if self._open and self._client._handle:
            self._client._lib.qno_rail_unsubscribe(self._client._handle, self._pid)
            self._open = False

    def __enter__(self) -> "Endpoint":
        return self

    def __exit__(self, *_args) -> None:
        self.close()

    @property
    def pid(self) -> int:
        return self._pid

    def notify(self, data: Any, flags: int = FLAG_NONE) -> bool:
        return self._client.notify(self._pid, data, flags=flags)

    def poll(self, struct_cls: Optional[Type] = None, max_bytes: int = 4096, with_meta: bool = False) -> Any:
        buf = (ctypes.c_uint8 * max_bytes)()
        out_len = ctypes.c_size_t(0)
        meta = QnoRailMeta()
        ok = self._client._lib.qno_rail_poll(
            self._client._handle, self._pid, buf, max_bytes, ctypes.byref(out_len), ctypes.byref(meta)
        )
        if not ok:
            return (None, None) if with_meta else None
        raw = bytes(buf[: out_len.value])
        val = _from_bytes(raw, struct_cls, meta.flags)
        return (val, meta) if with_meta else val

    def wait(self, timeout_ms: int = -1, struct_cls: Optional[Type] = None, max_bytes: int = 4096, with_meta: bool = False) -> Any:
        buf = (ctypes.c_uint8 * max_bytes)()
        out_len = ctypes.c_size_t(0)
        meta = QnoRailMeta()
        ok = self._client._lib.qno_rail_wait(
            self._client._handle, self._pid, buf, max_bytes, ctypes.byref(out_len), timeout_ms, ctypes.byref(meta)
        )
        if not ok:
            return (None, None) if with_meta else None
        raw = bytes(buf[: out_len.value])
        val = _from_bytes(raw, struct_cls, meta.flags)
        return (val, meta) if with_meta else val

    def transmit(self, req: Any, res_cls: Optional[Type] = None, timeout_ms: int = 200, max_bytes: int = 512) -> Any:
        return self._client.transmit(self._pid, req, res_cls=res_cls, timeout_ms=timeout_ms, max_bytes=max_bytes)

    def respond(self, req_seq: int, reply: Any, flags: int = FLAG_NONE) -> bool:
        return self._client.respond(self._pid, req_seq, reply, flags=flags)


class RailClient:
    def __init__(self, sock_path: str = DEFAULT_SOCK_PATH):
        self._lib = get_lib()
        self._handle = self._lib.qno_rail_connect(sock_path.encode("utf-8"))
        if not self._handle:
            raise ConnectionError(f"Could not connect to qno-raild at {sock_path}")
        self._rpc_refs = {}

    def close(self) -> None:
        if self._handle:
            self._lib.qno_rail_disconnect(self._handle)
            self._handle = None
            self._rpc_refs.clear()

    def __enter__(self) -> "RailClient":
        return self

    def __exit__(self, *_args) -> None:
        self.close()

    def endpoint(self, pid: int) -> Endpoint:
        return Endpoint(self, pid)

    # ---- Data Plane ----
    def notify(self, pid: int, data: Any, flags: int = FLAG_NONE) -> bool:
        raw, f = _to_bytes_and_flags(data, flags)
        arr = (ctypes.c_uint8 * len(raw)).from_buffer_copy(raw) if raw else None
        return bool(self._lib.qno_rail_notify(self._handle, pid, arr, len(raw), f))

    def transmit(self, pid: int, req: Any, res_cls: Optional[Type] = None, timeout_ms: int = 200, max_bytes: int = 512) -> Any:
        raw, f = _to_bytes_and_flags(req)
        arr = (ctypes.c_uint8 * len(raw)).from_buffer_copy(raw) if raw else None
        res_buf = (ctypes.c_uint8 * max_bytes)()
        out_len = ctypes.c_size_t(0)
        ok = self._lib.qno_rail_transmit(
            self._handle, pid, arr, len(raw), res_buf, max_bytes, ctypes.byref(out_len), timeout_ms, f
        )
        if not ok:
            return None
        return _from_bytes(bytes(res_buf[: out_len.value]), res_cls)

    def respond(self, pid: int, req_seq: int, reply: Any, flags: int = FLAG_NONE) -> bool:
        raw, f = _to_bytes_and_flags(reply, flags)
        arr = (ctypes.c_uint8 * len(raw)).from_buffer_copy(raw) if raw else None
        return bool(self._lib.qno_rail_respond(self._handle, pid, req_seq, arr, len(raw), f))

    # ---- RPC Plane (O(1) vtable indexed by fn_id) ----
    def bind(self, fn_id: int, fn: Callable, arg_cls: Optional[Type] = None) -> bool:
        def _trampoline(args_ptr, args_len, rep_ptr, rep_cap, out_len_ptr, _ctx):
            try:
                raw_args = ctypes.string_at(args_ptr, args_len) if args_len > 0 else b""
                if arg_cls is not None:
                    decoded = _from_bytes(raw_args, arg_cls)
                    res = fn(decoded)
                elif args_len == 0:
                    res = fn()
                else:
                    res = fn(raw_args)

                if res is None:
                    out_len_ptr[0] = 0
                    return 1
                raw_res, _ = _to_bytes_and_flags(res)
                if len(raw_res) > rep_cap:
                    return 0
                if raw_res:
                    ctypes.memmove(rep_ptr, raw_res, len(raw_res))
                out_len_ptr[0] = len(raw_res)
                return 1
            except Exception:
                return 0

        cb = RPC_CB_TYPE(_trampoline)
        if not self._lib.qno_rail_bind(self._handle, fn_id, cb, None):
            return False
        self._rpc_refs[fn_id] = cb  #keep strong ref against GC
        return True

    def unbind(self, fn_id: int) -> bool:
        self._rpc_refs.pop(fn_id, None)
        return bool(self._lib.qno_rail_unbind(self._handle, fn_id))

    def trigger(self, fn_id: int, arg: Any = None) -> bool:
        raw, _ = _to_bytes_and_flags(arg)
        arr = (ctypes.c_uint8 * len(raw)).from_buffer_copy(raw) if raw else None
        return bool(self._lib.qno_rail_trigger(self._handle, fn_id, arr, len(raw)))

    def call(self, fn_id: int, arg: Any = None, ret_cls: Optional[Type] = None, timeout_ms: int = 200, max_bytes: int = 512) -> Any:
        raw, _ = _to_bytes_and_flags(arg)
        arr = (ctypes.c_uint8 * len(raw)).from_buffer_copy(raw) if raw else None
        ret_buf = (ctypes.c_uint8 * max_bytes)()
        out_len = ctypes.c_size_t(0)
        ok = self._lib.qno_rail_call(
            self._handle, fn_id, arr, len(raw), ret_buf, max_bytes, ctypes.byref(out_len), timeout_ms
        )
        if not ok:
            return None
        return _from_bytes(bytes(ret_buf[: out_len.value]), ret_cls)

    def call_async(self, fn_id: int, arg: Any = None) -> CallToken:
        raw, _ = _to_bytes_and_flags(arg)
        arr = (ctypes.c_uint8 * len(raw)).from_buffer_copy(raw) if raw else None
        tok = self._lib.qno_rail_call_async(self._handle, fn_id, arr, len(raw))
        return CallToken(tok)

    def collect(self, token: CallToken, ret_cls: Optional[Type] = None, max_bytes: int = 512) -> Any:
        ret_buf = (ctypes.c_uint8 * max_bytes)()
        out_len = ctypes.c_size_t(0)
        ok = self._lib.qno_rail_collect(
            self._handle, ctypes.byref(token._raw), ret_buf, max_bytes, ctypes.byref(out_len)
        )
        if not ok:
            return None
        return _from_bytes(bytes(ret_buf[: out_len.value]), ret_cls)

    def cancel(self, token: CallToken) -> None:
        self._lib.qno_rail_cancel(self._handle, ctypes.byref(token._raw))
