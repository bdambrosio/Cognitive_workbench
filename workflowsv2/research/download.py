"""Fetch public files, and refuse any address on the home network.

A research project's model chooses the addresses, and text it has read can
influence that choice. So every address is resolved and checked before it is
contacted, including each redirect. A host that changes its DNS answer between
the check and the connection is not caught.
"""
from __future__ import annotations

import ipaddress
import os
import re
import socket
import urllib.request
from pathlib import Path
from urllib.parse import unquote, urljoin, urlparse

import requests

MAX_FILE_BYTES = 1024 ** 3
MAX_REDIRECTS = 5
_HEADERS = {"User-Agent": "Mozilla/5.0 (compatible; research-runner/1.0)"}


class Refused(Exception):
    """The address or the file is not one the project may fetch."""


def check_public(url: str) -> None:
    """Raise Refused unless `url` is http(s) and every address its host
    resolves to is a public one."""
    parts = urlparse(url)
    if parts.scheme not in ("http", "https") or not parts.hostname:
        raise Refused(f"{url!r} is not an http or https address")
    try:
        infos = socket.getaddrinfo(parts.hostname, None, type=socket.SOCK_STREAM)
    except (OSError, UnicodeError) as e:
        raise Refused(f"{parts.hostname} could not be resolved ({e})")
    for info in infos:
        ip = ipaddress.ip_address(info[4][0].split("%")[0])
        if not ip.is_global or ip.is_multicast:
            raise Refused(f"{parts.hostname} is {ip}, which is not a public address")


class _CheckedRedirects(urllib.request.HTTPRedirectHandler):
    def redirect_request(self, req, fp, code, msg, headers, newurl):
        check_public(newurl)
        return super().redirect_request(req, fp, code, msg, headers, newurl)


def guard_urllib() -> None:
    """Make every later `urlopen` in this process check its redirects.
    fetch-text downloads through `urlopen`."""
    urllib.request.install_opener(urllib.request.build_opener(_CheckedRedirects()))


def _name(url: str, wanted: str) -> str:
    name = wanted or unquote(urlparse(url).path).rsplit("/", 1)[-1] or "download"
    name = re.sub(r"[^\w.\-]+", "_", name).lstrip(".")[:120]
    if not name:
        raise Refused("give a `name` made of letters, digits, dots, hyphens or underscores")
    return name


def download(url: str, into: Path, name: str = "", room: int = MAX_FILE_BYTES,
             timeout: float = 900.0) -> Path:
    """Fetch one file into `into` and return its path. `room` is how many
    bytes the project may still download."""
    import time
    limit = min(room, MAX_FILE_BYTES)
    path = into / _name(url, name)
    if path.exists():
        raise Refused(f"downloads/{path.name} exists already; give another `name`")
    deadline = time.monotonic() + timeout
    with requests.Session() as http:
        # No proxy settings and no .netrc credentials from this machine.
        http.trust_env = False
        for _ in range(MAX_REDIRECTS + 1):
            check_public(url)
            resp = http.get(url, headers=_HEADERS, stream=True, timeout=60,
                            allow_redirects=False)
            if not resp.is_redirect:
                break
            url = urljoin(url, resp.headers["Location"])
            resp.close()
        else:
            raise Refused(f"more than {MAX_REDIRECTS} redirects")
        with resp:
            if resp.status_code != 200:
                raise Refused(f"the server answered {resp.status_code} {resp.reason}")
            part = path.with_name(path.name + ".part")
            size = 0
            try:
                with open(part, "wb") as f:
                    for chunk in resp.iter_content(1 << 20):
                        size += len(chunk)
                        if size > limit:
                            raise Refused(f"larger than the {limit:,} bytes allowed")
                        if time.monotonic() > deadline:
                            raise Refused(f"not finished after {timeout:.0f} seconds")
                        f.write(chunk)
                os.replace(part, path)
            finally:
                part.unlink(missing_ok=True)
    return path
