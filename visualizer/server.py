#!/usr/bin/env python3
"""A small web bridge between your browser and your running runtime.

    make run            # terminal 1: your runtime, leave it running
    make visualizer     # terminal 2: then open http://127.0.0.1:8367/

A browser cannot open a raw TCP socket, so this server holds one TCP
connection to your runtime's gateway (127.0.0.1:9095, the course
rosbridge protocol, one JSON object per line) and offers it to the pages in
static/ as a few JSON-over-HTTP calls:

    POST /api/call       {"service", "args", "timeout"}   -> the service_response
    POST /api/publish    {"topic", "type", "msg"}         -> {"ok": true}
    POST /api/subscribe  {"topic", "type"}                -> {"ok": true}
    GET  /api/latest?topic=/path&after=N                  -> {"seq", "msg"}
    GET  /api/status                                      -> connection state

It is a development tool, not part of your runtime: `make run` must not
start it, and nothing here is graded. Python 3 standard library only; it
listens on 127.0.0.1 only. Course-supplied (the visualizer kit); change it
as you like.
"""

from __future__ import annotations

import argparse
import collections
import itertools
import json
import socket
import threading
import time
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any
from urllib.parse import parse_qs, urlparse

HERE = Path(__file__).resolve().parent
STATIC = HERE / "static"
RESERVED_PORTS = {9090, 9095, 9096}  # the course runtime's ports
MAX_BODY = 8 * 1024 * 1024  # room for a robot description (up to 1 MiB) in a request
CONTENT_TYPES = {".html": "text/html; charset=utf-8", ".js": "text/javascript; charset=utf-8",
                 ".css": "text/css; charset=utf-8", ".json": "application/json",
                 ".svg": "image/svg+xml", ".png": "image/png"}
# The pages a kit can contain; only the ones present in static/ are listed.
# EXTEND HERE: add your own pages to this list.
PAGES = (("astar.html", "Project 1: A*"),
         ("fk.html", "Project 3: forward kinematics"),
         ("ik.html", "Project 4: inverse kinematics"))


class Runtime:
    """One TCP connection to the gateway, shared by every browser request.

    A reader thread routes each incoming line: a service_response wakes the
    request waiting for its id, a publish becomes the newest message of its
    topic, and status lines are kept for the status page. If the connection
    drops, the next request reconnects and repeats the subscriptions.
    """

    def __init__(self, host: str, port: int) -> None:
        self.host, self.port = host, port
        self.lock = threading.Lock()          # guards everything below
        self.send_lock = threading.Lock()     # one line at a time on the socket
        self.changed = threading.Condition(self.lock)
        self.sock: socket.socket | None = None
        self.error = "not connected yet"
        self.ids = itertools.count(1)
        self.replies: dict[str, dict] = {}    # call id -> service_response
        self.waiting: set[str] = set()
        self.subscriptions: dict[str, str] = {}   # topic -> type
        self.advertised: dict[str, str] = {}
        self.latest: dict[str, tuple[int, Any]] = {}  # topic -> (seq, msg)
        self.statuses: collections.deque = collections.deque(maxlen=20)

    # -- connection ---------------------------------------------------------

    def _connect_locked(self) -> socket.socket:
        if self.sock is not None:
            return self.sock
        try:
            sock = socket.create_connection((self.host, self.port), timeout=2.0)
        except OSError as error:
            self.error = f"cannot reach {self.host}:{self.port} ({error}); is `make run` running?"
            raise ConnectionError(self.error) from None
        sock.settimeout(None)
        self.sock, self.error = sock, ""
        threading.Thread(target=self._read, args=(sock,), daemon=True).start()
        self.advertised.clear()
        for topic, msg_type in self.subscriptions.items():  # resubscribe after a reconnect
            sock.sendall(json.dumps({"op": "subscribe", "topic": topic, "type": msg_type}).encode() + b"\n")
        return sock

    def _send(self, message: dict) -> None:
        """Send one line. Call without holding self.lock: a large send must not block the reader."""
        with self.lock:
            sock = self._connect_locked()
        try:
            with self.send_lock:
                sock.sendall(json.dumps(message).encode("utf-8") + b"\n")
        except OSError as error:
            with self.lock:
                self._drop_locked(sock, f"send failed: {error}")
            raise ConnectionError(f"send failed: {error}") from None

    def _drop_locked(self, sock: socket.socket, reason: str) -> None:
        if self.sock is sock:
            self.sock, self.error = None, reason
            sock.close()
            self.changed.notify_all()

    def _read(self, sock: socket.socket) -> None:
        buffer = b""
        while True:
            try:
                chunk = sock.recv(1 << 16)
            except OSError:
                chunk = b""
            if not chunk:
                with self.lock:
                    self._drop_locked(sock, "the gateway closed the connection")
                return
            buffer += chunk
            while b"\n" in buffer:  # lines can be large (a URDF): read to the newline
                line, buffer = buffer.split(b"\n", 1)
                if line.strip():
                    self._route(line)

    def _route(self, line: bytes) -> None:
        try:
            message = json.loads(line)
        except ValueError:
            return
        if not isinstance(message, dict):
            return
        op = message.get("op")
        with self.lock:
            if op == "service_response" and str(message.get("id")) in self.waiting:
                self.replies[str(message.get("id"))] = message
            elif op == "publish" and isinstance(message.get("topic"), str):
                seq = self.latest.get(message["topic"], (0, None))[0] + 1
                self.latest[message["topic"]] = (seq, message.get("msg"))
            elif op == "status":
                self.statuses.append(message)
            # EXTEND HERE: keep a history of a topic instead of only its newest message.
            self.changed.notify_all()

    # -- what the HTTP API offers ------------------------------------------

    def call(self, service: str, args: Any, timeout: float) -> dict:
        with self.lock:
            call_id = f"viz-{next(self.ids)}"
            self.waiting.add(call_id)
        failed = {"op": "service_response", "service": service, "result": False, "values": {}}
        try:
            self._send({"op": "call_service", "service": service, "id": call_id, "args": args})
            with self.lock:
                deadline = time.monotonic() + timeout
                while call_id not in self.replies:
                    remaining = deadline - time.monotonic()
                    if remaining <= 0:
                        return {**failed, "status": f"visualizer: no reply within {timeout} s"}
                    if self.sock is None:
                        return {**failed, "status": f"visualizer: {self.error}"}
                    self.changed.wait(remaining)
                return self.replies.pop(call_id)
        finally:
            with self.lock:
                self.waiting.discard(call_id)
                self.replies.pop(call_id, None)

    def publish(self, topic: str, msg_type: str, msg: Any, repeat: int) -> None:
        with self.lock:
            fresh = self.advertised.get(topic) != msg_type
            self.advertised[topic] = msg_type
        if fresh:
            self._send({"op": "advertise", "topic": topic, "type": msg_type})
            time.sleep(0.2)  # there is no advertise acknowledgement; give the runtime a moment
        for index in range(repeat):  # no latching: a few copies make a lost one harmless
            if index:
                time.sleep(0.05)
            self._send({"op": "publish", "topic": topic, "msg": msg})

    def subscribe(self, topic: str, msg_type: str) -> None:
        with self.lock:
            known = topic in self.subscriptions and self.sock is not None
            self.subscriptions[topic] = msg_type
        if not known:
            self._send({"op": "subscribe", "topic": topic, "type": msg_type})

    def newest(self, topic: str, after: int, wait: float) -> tuple[int, Any]:
        """The newest message on topic once its seq passes `after`, waiting up to `wait` s."""
        with self.lock:
            deadline = time.monotonic() + wait
            while self.latest.get(topic, (0, None))[0] <= after:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    break
                self.changed.wait(remaining)
            return self.latest.get(topic, (0, None))

    def status(self) -> dict:
        with self.lock:
            if self.sock is None:
                try:
                    self._connect_locked()
                except ConnectionError:
                    pass
            return {"connected": self.sock is not None, "gateway": f"{self.host}:{self.port}",
                    "error": self.error, "subscriptions": sorted(self.subscriptions),
                    "recent_status": list(self.statuses)}


class Handler(BaseHTTPRequestHandler):
    runtime: Runtime  # set in main()
    server_version = "autorob-visualizer/1.0"

    def log_message(self, format: str, *args: Any) -> None:  # quiet: no line per poll
        pass

    def _reply(self, code: int, body: bytes, content_type: str) -> None:
        self.send_response(code)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _json(self, value: Any, code: int = 200) -> None:
        self._reply(code, json.dumps(value).encode("utf-8"), "application/json")

    def _local_host(self) -> bool:
        # Only pages served by this server may use it (no other web site).
        host = self.headers.get("Host", "")
        return host in (f"127.0.0.1:{self.server.server_port}", f"localhost:{self.server.server_port}")

    def do_GET(self) -> None:
        if not self._local_host():
            return self._json({"error": "use http://127.0.0.1 or http://localhost"}, 403)
        url = urlparse(self.path)
        query = parse_qs(url.query)
        if url.path == "/api/status":
            return self._json(self.runtime.status())
        if url.path == "/api/latest":
            topic = query.get("topic", [""])[0]
            after = int(query.get("after", ["0"])[0] or 0)
            seq, msg = self.runtime.newest(topic, after, wait=1.0)
            return self._json({"seq": seq, "msg": msg})
        if url.path == "/":
            return self._index()
        name = url.path.lstrip("/")
        # Serve only plain file names that exist in static/.
        if name and "/" not in name and not name.startswith(".") and (STATIC / name).is_file():
            content_type = CONTENT_TYPES.get((STATIC / name).suffix, "application/octet-stream")
            return self._reply(200, (STATIC / name).read_bytes(), content_type)
        self._json({"error": "not found"}, 404)

    def _index(self) -> None:
        links = "".join(f'<li><a href="/{page}">{title}</a></li>'
                        for page, title in PAGES if (STATIC / page).is_file()) or "<li>no page in static/</li>"
        body = ("<!doctype html><meta charset=utf-8><title>Autorob visualizer</title>"
                '<link rel=stylesheet href="/style.css"><main><h1>Autorob visualizer</h1>'
                f"<ul>{links}</ul></main>")
        self._reply(200, body.encode("utf-8"), "text/html; charset=utf-8")

    def do_POST(self) -> None:
        # JSON content type: a browser will not send that to us from another site.
        if not self._local_host() or self.headers.get("Content-Type", "").split(";")[0] != "application/json":
            return self._json({"error": "JSON requests from this page only"}, 403)
        length = int(self.headers.get("Content-Length") or 0)
        if length > MAX_BODY:
            return self._json({"error": "request too large"}, 413)
        try:
            request = json.loads(self.rfile.read(length) or b"{}")
            path = urlparse(self.path).path
            if path == "/api/call":
                reply = self.runtime.call(str(request["service"]), request.get("args", {}),
                                          float(request.get("timeout", 10.0)))
                return self._json(reply)
            if path == "/api/publish":
                self.runtime.publish(str(request["topic"]), str(request.get("type", "")),
                                     request.get("msg"), max(1, min(int(request.get("repeat", 1)), 5)))
                return self._json({"ok": True})
            if path == "/api/subscribe":
                self.runtime.subscribe(str(request["topic"]), str(request.get("type", "")))
                return self._json({"ok": True})
            # EXTEND HERE: add your own endpoints (for example, saving a recording to a file).
            return self._json({"error": "not found"}, 404)
        except ConnectionError as error:
            return self._json({"error": str(error)}, HTTPStatus.SERVICE_UNAVAILABLE)
        except (KeyError, TypeError, ValueError) as error:
            return self._json({"error": f"bad request: {error!r}"}, 400)


def main() -> None:
    parser = argparse.ArgumentParser(description="Browser visualizer bridge for your course runtime.")
    parser.add_argument("--port", type=int, default=8367, help="HTTP port for your browser (default 8367)")
    parser.add_argument("--gateway-port", type=int, default=9095, help="your runtime's gateway port")
    options = parser.parse_args()
    if options.port in RESERVED_PORTS:
        parser.error(f"port {options.port} belongs to the course runtime; pick another")
    Handler.runtime = Runtime("127.0.0.1", options.gateway_port)
    server = ThreadingHTTPServer(("127.0.0.1", options.port), Handler)
    server.daemon_threads = True
    print(f"Visualizer: open http://127.0.0.1:{options.port}/  (gateway 127.0.0.1:{options.gateway_port}; Ctrl-C stops)",
          flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()


if __name__ == "__main__":
    main()
