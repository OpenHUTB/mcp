"""Optional Town10HD illustrations. Place lookup always uses the bundled JSON."""
from hashlib import sha256
from http.client import HTTPException
from pathlib import Path
from tempfile import NamedTemporaryFile
from threading import Lock
from time import sleep
from urllib.parse import quote
from urllib.request import Request, urlopen


# Public town10hd-v1 snapshot. Never derive remote paths from request parameters.
SOURCE = "https://raw.githubusercontent.com/MASPV/MCP-VLN/e116377a278456ac409348ad097891adcf0cbc37/map_data/"
IMAGES = {
    "places": ("Town10HD_澄湾城区地名详图.png", 12782462,
               "36c2c7f2269ffc556d9d671094902e90f15268154f7779117819556c9d56ef26"),
    "buildings": ("Town10HD_澄湾城区建筑门牌图.png", 12681103,
                  "1967c9dbc1cfc24f16325c9bb1ccfb780bdc59957d097780de79bca5f71a1970"),
}
_LOCKS = {kind: Lock() for kind in IMAGES}


def _valid(path, size, digest):
    try:
        if path.stat().st_size != size:
            return False
        checksum = sha256()
        with path.open("rb") as stream:
            while chunk := stream.read(256 * 1024):
                checksum.update(chunk)
        return checksum.hexdigest() == digest
    except OSError:
        return False


def _download(url, size, tmp):
    # Resume only within this request. Never trust a partial file from disk.
    for attempt in range(3):
        offset = tmp.tell()
        request = Request(url, headers={"Range": f"bytes={offset}-"} if offset else {})
        try:
            with urlopen(request, timeout=30) as response:
                if getattr(response, "status", 200) == 206:
                    if response.headers.get("Content-Range") != f"bytes {offset}-{size-1}/{size}":
                        raise ValueError("地图续传范围有误。")
                elif offset:
                    tmp.seek(0)
                    tmp.truncate()
                while chunk := response.read(128 * 1024):
                    if tmp.tell() + len(chunk) > size:
                        raise ValueError("地图超出预期大小。")
                    tmp.write(chunk)
                if tmp.tell() == size:
                    return
                raise OSError("地图下载不完整。")
        except ValueError as exc:
            raise OSError(str(exc)) from exc
        except (HTTPException, OSError) as exc:
            if attempt == 2 or getattr(exc, "code", 0) in (401, 403, 404):
                raise OSError("地图下载中断。") from exc
            sleep(attempt + 1)


def resolve(kind, folder, legacy):
    name, size, digest = IMAGES[kind]
    cached = folder / "cache" / name
    with _LOCKS[kind]:
        for file in dict.fromkeys((folder / name, legacy / name, cached)):
            if _valid(file, size, digest):
                return file
        cached.parent.mkdir(parents=True, exist_ok=True)
        # Never overwrite manually supplied originals. A failed transfer must
        # not expose a partial image to a second request or another process.
        tmp = NamedTemporaryFile(dir=cached.parent, suffix=".part", delete=False)
        part = Path(tmp.name)
        try:
            with tmp:
                _download(SOURCE + quote(name), size, tmp)
            if not _valid(part, size, digest):
                raise OSError("地图校验失败。")
            part.replace(cached)
        finally:
            part.unlink(missing_ok=True)
        return cached
