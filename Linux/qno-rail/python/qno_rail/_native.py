"""Low-level ctypes bindings to libqnorail.so."""

import ctypes
import os
from pathlib import Path

FLAG_NONE = 0x00
FLAG_MORE = 0x01
FLAG_FIRST = 0x02
FLAG_LAST = 0x04
FLAG_REQUEST = 0x08
FLAG_RESPONSE = 0x10
FLAG_STRING = 0x20
FLAG_RPC = 0x40
FLAG_ERROR = 0x80

DEFAULT_SOCK_PATH = "/run/qno-rail/rail.sock"


class QnoRailMeta(ctypes.Structure):
    _fields_ = [
        ("id", ctypes.c_uint16),
        ("flags", ctypes.c_uint8),
        ("seq", ctypes.c_uint8),
    ]


class QnoRailCallToken(ctypes.Structure):
    _fields_ = [
        ("slot", ctypes.c_int32),
        ("seq", ctypes.c_uint8),
        ("fn_id", ctypes.c_uint16),
    ]


RPC_CB_TYPE = ctypes.CFUNCTYPE(
    ctypes.c_int,
    ctypes.POINTER(ctypes.c_uint8),
    ctypes.c_size_t,
    ctypes.POINTER(ctypes.c_uint8),
    ctypes.c_size_t,
    ctypes.POINTER(ctypes.c_size_t),
    ctypes.c_void_p,
)


def _find_library() -> str:
    env_path = os.environ.get("QNO_RAIL_LIB")
    if env_path and os.path.exists(env_path):
        return env_path

    candidates = [
        Path("/usr/local/lib/libqnorail.so"),
        Path("/usr/lib/libqnorail.so"),
        Path(__file__).resolve().parents[3] / "build" / "libqnorail.so",
    ]
    for path in candidates:
        if path.exists():
            return str(path)
    return "libqnorail.so"


_lib = None


def get_lib() -> ctypes.CDLL:
    global _lib
    if _lib is not None:
        return _lib

    lib = ctypes.CDLL(_find_library())

    c_vp = ctypes.c_void_p
    c_u8p = ctypes.POINTER(ctypes.c_uint8)
    c_sz = ctypes.c_size_t
    c_szp = ctypes.POINTER(ctypes.c_size_t)
    c_u16 = ctypes.c_uint16
    c_u8 = ctypes.c_uint8
    c_u32 = ctypes.c_uint32
    c_i32 = ctypes.c_int32
    c_metap = ctypes.POINTER(QnoRailMeta)
    c_tokp = ctypes.POINTER(QnoRailCallToken)

    lib.qno_rail_connect.argtypes = [ctypes.c_char_p]
    lib.qno_rail_connect.restype = c_vp

    lib.qno_rail_disconnect.argtypes = [c_vp]
    lib.qno_rail_disconnect.restype = None

    lib.qno_rail_subscribe.argtypes = [c_vp, c_u16]
    lib.qno_rail_subscribe.restype = ctypes.c_int

    lib.qno_rail_unsubscribe.argtypes = [c_vp, c_u16]
    lib.qno_rail_unsubscribe.restype = ctypes.c_int

    lib.qno_rail_notify.argtypes = [c_vp, c_u16, c_u8p, c_sz, c_u8]
    lib.qno_rail_notify.restype = ctypes.c_int

    lib.qno_rail_poll.argtypes = [c_vp, c_u16, c_u8p, c_sz, c_szp, c_metap]
    lib.qno_rail_poll.restype = ctypes.c_int

    lib.qno_rail_wait.argtypes = [c_vp, c_u16, c_u8p, c_sz, c_szp, c_i32, c_metap]
    lib.qno_rail_wait.restype = ctypes.c_int

    lib.qno_rail_transmit.argtypes = [c_vp, c_u16, c_u8p, c_sz, c_u8p, c_sz, c_szp, c_u32, c_u8]
    lib.qno_rail_transmit.restype = ctypes.c_int

    lib.qno_rail_respond.argtypes = [c_vp, c_u16, c_u8, c_u8p, c_sz, c_u8]
    lib.qno_rail_respond.restype = ctypes.c_int

    lib.qno_rail_bind.argtypes = [c_vp, c_u16, RPC_CB_TYPE, c_vp]
    lib.qno_rail_bind.restype = ctypes.c_int

    lib.qno_rail_unbind.argtypes = [c_vp, c_u16]
    lib.qno_rail_unbind.restype = ctypes.c_int

    lib.qno_rail_trigger.argtypes = [c_vp, c_u16, c_u8p, c_sz]
    lib.qno_rail_trigger.restype = ctypes.c_int

    lib.qno_rail_call.argtypes = [c_vp, c_u16, c_u8p, c_sz, c_u8p, c_sz, c_szp, c_u32]
    lib.qno_rail_call.restype = ctypes.c_int

    lib.qno_rail_call_async.argtypes = [c_vp, c_u16, c_u8p, c_sz]
    lib.qno_rail_call_async.restype = QnoRailCallToken

    lib.qno_rail_collect.argtypes = [c_vp, c_tokp, c_u8p, c_sz, c_szp]
    lib.qno_rail_collect.restype = ctypes.c_int

    lib.qno_rail_cancel.argtypes = [c_vp, c_tokp]
    lib.qno_rail_cancel.restype = None

    _lib = lib
    return _lib
