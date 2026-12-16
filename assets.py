"""Direct CAD downloads and a plain local folder."""
import hashlib
import ipaddress
import os
from pathlib import Path
import socket
import tempfile
from urllib.parse import urlsplit

import httpx

ROOT = Path(os.getenv("FACTORY_CAD", Path.home()/".manufactory/cad")).resolve()
FORMATS = {".step", ".stp", ".obj", ".stl"}
LIMIT = 64 * 1024 * 1024


def asset_download(url: str) -> dict[str, object]:
    """Save one authorized public HTTPS CAD file. Provide the final direct URL, not a webpage."""
    src = urlsplit(url)
    suffix = Path(src.path).suffix.lower()
    if (src.scheme != "https" or not src.hostname or src.username is not None
            or src.port not in (None, 443) or suffix not in FORMATS):
        raise ValueError("Expected a public HTTPS STEP, STP, OBJ or STL URL")
    host = src.hostname.encode("idna").decode()
    addr = socket.getaddrinfo(host, 443, type=socket.SOCK_STREAM)[0][4][0]
    ip = ipaddress.ip_address(addr)
    if not ip.is_global or ip.is_multicast:
        raise ValueError("Public hosts only")
    # Pin the validated address while keeping TLS and HTTP bound to the original host.
    endpoint = httpx.URL(url).copy_with(host=addr)
    ROOT.mkdir(mode=0o700, parents=True, exist_ok=True)
    digest = hashlib.sha256()
    with tempfile.TemporaryDirectory(dir=ROOT) as tmp:
        part = Path(tmp)/"download"
        with httpx.Client(trust_env=False, timeout=30) as client:
            with client.stream("GET", endpoint, headers={"Host":host,"Accept-Encoding":"identity"},
                               extensions={"sni_hostname":host}) as response, part.open("wb") as out:
                if response.status_code != 200 or "html" in response.headers.get("content-type","").lower():
                    raise ValueError("Expected a direct file response without redirects")
                for chunk in response.iter_bytes(65536):
                    if out.tell()+len(chunk)>LIMIT:
                        raise ValueError("CAD file exceeds 64 MiB")
                    out.write(chunk)
                    digest.update(chunk)
        with part.open("rb") as stream:
            head = stream.read(256).strip().lower()
        if not head or head.startswith((b"<", b"version https://git-lfs")):
            raise ValueError("Missing CAD data")
        target = ROOT/(digest.hexdigest()+suffix)
        part.replace(target)
    return dict(file=str(target),sha256=digest.hexdigest(),bytes=target.stat().st_size)


def asset_list() -> list[str]:
    """List the actual CAD files in the local folder without network access."""
    return sorted(str(p) for p in ROOT.glob("*")
                  if p.suffix.lower() in FORMATS and not p.is_symlink() and p.is_file())
