"""Tablet pairing: a PIN for every device that is not this computer.

With `--tablet` (host 0.0.0.0) anyone on the network could otherwise open the editor and drive
the robot. The bridge prints a 4-digit PIN at start; a tablet opens the address, types the PIN
once, and gets a cookie. The computer itself (loopback) never needs one.
"""

from __future__ import annotations

import hashlib
import hmac
import secrets
import time
from urllib.parse import parse_qs

COOKIE = "go2pin"
MAX_WRONG = 5               # wrong PINs in a row ...
LOCKOUT_S = 60.0            # ... lock pairing for this long, for everyone
LOOPBACK = {"127.0.0.1", "::1", "localhost"}

_PAGE = """<!doctype html><html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1, viewport-fit=cover">
<title>Go2 Blocks</title>
<style>
html,body{{margin:0;height:100%;font-family:"Nunito","Helvetica Neue",Arial,sans-serif;
background:#f4f7fb;color:#1f2a44}}
main{{min-height:100%;display:grid;place-items:center;padding:24px}}
form{{background:#fff;border:1px solid #dbe2ee;border-radius:16px;padding:28px;width:min(360px,100%);
box-sizing:border-box;text-align:center}}
h1{{margin:0 0 6px;font-size:24px}}p{{margin:0 0 18px;color:#5d6b85}}
input{{font:inherit;font-size:32px;letter-spacing:.4em;text-align:center;width:100%;box-sizing:border-box;
padding:10px;border:2px solid #dbe2ee;border-radius:12px}}
button{{margin-top:16px;font:inherit;font-weight:800;font-size:20px;width:100%;min-height:56px;
border:0;border-radius:12px;background:#4c97ff;color:#fff}}
.err{{color:#b71c1c;font-weight:700;margin-top:12px}}
</style></head><body><main><form method="post" action="/pair">
<h1>Go2 Blocks</h1><p>Ask your teacher for the 4-digit code.</p>
<input name="pin" inputmode="numeric" pattern="[0-9]*" maxlength="4" autocomplete="off" autofocus required>
<button type="submit">Connect</button>{error}</form></main></body></html>"""


class Pairing:
    """ASGI middleware: lets loopback clients and paired tablets through."""

    def __init__(self, app, pin: str) -> None:
        self.app = app
        self.pin = pin
        self._salt = secrets.token_bytes(16)
        self.token = hmac.new(self._salt, pin.encode(), hashlib.sha256).hexdigest()
        self._wrong = 0
        self._locked_until = 0.0

    @staticmethod
    def new_pin() -> str:
        return f"{secrets.randbelow(10000):04d}"

    @staticmethod
    def _cookie(scope) -> str:
        for name, value in scope.get("headers", []):
            if name == b"cookie":
                for part in value.decode("latin-1").split(";"):
                    key, _, val = part.strip().partition("=")
                    if key == COOKIE:
                        return val
        return ""

    def _paired(self, scope) -> bool:
        client = scope.get("client")
        if client and client[0] in LOOPBACK:
            return True
        return hmac.compare_digest(self._cookie(scope), self.token)

    async def __call__(self, scope, receive, send) -> None:
        kind = scope["type"]
        if kind not in ("http", "websocket") or self._paired(scope):
            if kind == "http" and scope["path"] == "/pair":
                return await _redirect(send, "/")
            return await self.app(scope, receive, send)

        if kind == "websocket":
            await receive()                         # the connect message
            return await send({"type": "websocket.close", "code": 4401})

        if scope["path"] == "/pair" and scope["method"] == "POST":
            return await self._try(scope, receive, send)
        if scope["method"] == "GET" and not scope["path"].startswith("/api/"):
            return await _html(send, _PAGE.format(error=""))
        await _text(send, 401, "pairing required")

    async def _try(self, scope, receive, send) -> None:
        body = b""
        while True:
            msg = await receive()
            body += msg.get("body", b"")
            if not msg.get("more_body"):
                break
        pin = parse_qs(body.decode("utf-8", "replace")).get("pin", [""])[0].strip()
        now = time.monotonic()
        if now < self._locked_until:
            err = '<p class="err">Too many tries. Wait a minute.</p>'
            return await _html(send, _PAGE.format(error=err), 429)
        if hmac.compare_digest(pin, self.pin):
            self._wrong = 0
            return await _redirect(send, "/", cookie=(
                f"{COOKIE}={self.token}; Path=/; HttpOnly; SameSite=Strict; Max-Age=43200"))
        self._wrong += 1
        if self._wrong >= MAX_WRONG:
            self._wrong = 0
            self._locked_until = now + LOCKOUT_S
        await _html(send, _PAGE.format(error='<p class="err">Wrong code.</p>'), 403)


async def _html(send, text: str, status: int = 200) -> None:
    body = text.encode()
    await send({"type": "http.response.start", "status": status, "headers": [
        (b"content-type", b"text/html; charset=utf-8"),
        (b"content-length", str(len(body)).encode()), (b"cache-control", b"no-store")]})
    await send({"type": "http.response.body", "body": body})


async def _text(send, status: int, text: str) -> None:
    body = text.encode()
    await send({"type": "http.response.start", "status": status, "headers": [
        (b"content-type", b"text/plain"), (b"content-length", str(len(body)).encode())]})
    await send({"type": "http.response.body", "body": body})


async def _redirect(send, to: str, cookie: str | None = None) -> None:
    headers = [(b"location", to.encode()), (b"content-length", b"0")]
    if cookie:
        headers.append((b"set-cookie", cookie.encode()))
    await send({"type": "http.response.start", "status": 303, "headers": headers})
    await send({"type": "http.response.body", "body": b""})
