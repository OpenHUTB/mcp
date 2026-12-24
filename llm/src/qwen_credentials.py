"""Write the current user's Windows DPAPI file in the format read by vln/Main/language.py."""
import ctypes
from ctypes import wintypes
import os
from pathlib import Path
from tempfile import NamedTemporaryFile


class Blob(ctypes.Structure):
    _fields_ = [("size", wintypes.DWORD), ("data", ctypes.POINTER(ctypes.c_ubyte))]


def path():
    return Path(os.environ["LOCALAPPDATA"]) / "OpenHUTB" / "dashscope-key.dpapi"


def configured():
    return bool(os.getenv("DASHSCOPE_API_KEY", "").strip()) or (
        os.name == "nt" and bool(os.getenv("LOCALAPPDATA")) and path().is_file()
    )


def save(key):
    raw = bytearray(key, "utf-16-le")
    buf = (ctypes.c_ubyte * len(raw)).from_buffer(raw)
    source, output = Blob(len(buf), buf), Blob()
    protect = ctypes.WinDLL("crypt32", use_last_error=True).CryptProtectData
    protect.argtypes = [ctypes.POINTER(Blob), wintypes.LPCWSTR, ctypes.c_void_p,
                        ctypes.c_void_p, ctypes.c_void_p, wintypes.DWORD, ctypes.POINTER(Blob)]
    protect.restype = wintypes.BOOL
    release = ctypes.WinDLL("kernel32").LocalFree
    release.argtypes = [ctypes.c_void_p]
    release.restype = ctypes.c_void_p
    try:
        if not protect(ctypes.byref(source), None, None, None, None, 1, ctypes.byref(output)):
            raise ctypes.WinError(ctypes.get_last_error())
        encrypted = ctypes.string_at(output.data, output.size).hex()
    finally:
        ctypes.memset(buf, 0, len(raw))
        if output.data:
            release(output.data)
    target = path()
    target.parent.mkdir(parents=True, exist_ok=True)
    with NamedTemporaryFile(dir=target.parent, delete=False) as tmp:
        temp = Path(tmp.name)
    try:
        temp.write_text(encrypted, encoding="ascii")
        temp.replace(target)
    finally:
        temp.unlink(missing_ok=True)
