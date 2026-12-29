"""Shared configuration and credentials for the Qwen API."""

import ctypes
import os
from ctypes import wintypes
from pathlib import Path
from urllib.parse import urlsplit

MODEL = "qwen3.8-flash"
DEFAULT_BASE_URL = "https://dashscope.aliyuncs.com/compatible-mode/v1"
MIN_STANDOFF_M = 4.0
class DataBlob(ctypes.Structure):
    _fields_ = [("size", wintypes.DWORD), ("data", ctypes.POINTER(ctypes.c_ubyte))]


def api_key():
    process_key = os.environ.get("DASHSCOPE_API_KEY", "").strip()
    if process_key:
        return process_key
    path = Path(os.environ["LOCALAPPDATA"]) / "OpenHUTB" / "dashscope-key.dpapi"
    if not path.is_file():
        raise RuntimeError("请在当前 Windows 用户配置百炼密钥，或设置 DASHSCOPE_API_KEY。")

    encrypted = bytes.fromhex(path.read_text(encoding="ascii"))
    buffer = (ctypes.c_ubyte * len(encrypted)).from_buffer_copy(encrypted)
    source = DataBlob(len(encrypted), buffer)
    output = DataBlob()
    unprotect = ctypes.WinDLL("crypt32", use_last_error=True).CryptUnprotectData
    unprotect.argtypes = [ctypes.POINTER(DataBlob), ctypes.c_void_p, ctypes.c_void_p,
                          ctypes.c_void_p, ctypes.c_void_p, wintypes.DWORD, ctypes.POINTER(DataBlob)]
    unprotect.restype = wintypes.BOOL
    if not unprotect(ctypes.byref(source), None, None, None, None, 1, ctypes.byref(output)):
        raise RuntimeError("当前 Windows 用户无法解密已保存的百炼密钥。")
    free = ctypes.windll.kernel32.LocalFree
    free.argtypes = [ctypes.c_void_p]
    free.restype = ctypes.c_void_p
    try:
        return ctypes.string_at(output.data, output.size).decode("utf-16-le")
    finally:
        ctypes.memset(output.data, 0, output.size)
        free(output.data)


def base_url():
    url = os.environ.get("DASHSCOPE_BASE_URL", DEFAULT_BASE_URL).strip().rstrip("/")
    parsed = urlsplit(url)
    host = parsed.hostname or ""
    official = (host in {"dashscope.aliyuncs.com", "dashscope-intl.aliyuncs.com"}
                or host.endswith((".dashscope.aliyuncs.com", ".maas.aliyuncs.com")))
    if parsed.scheme != "https" or not official or parsed.path != "/compatible-mode/v1":
        raise RuntimeError("DASHSCOPE_BASE_URL 必须是百炼官方 HTTPS 兼容接口地址，以 /compatible-mode/v1 结尾。")
    return url
