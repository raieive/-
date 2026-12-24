"""ROS-independent core of the bridge node.

It listens for the Windows gateway (one connection, JSON lines), keeps the latest Pico status,
runs commands with a blocking API for ROS services, and forwards the operator heartbeat.

Heartbeat rule: the Pico stops if it gets no heartbeat for 1 s. The bridge forwards one every
250 ms only while an operator heartbeat (ROS topic /cleaner/heartbeat) arrived within
`operator_timeout_s`. If the operator goes silent while the Pico is driving, the bridge sends
stop right away instead of waiting for the Pico's timeout.

Unit-tested without ROS (ros2/test/test_bridge_e2e.py); node.py wraps it for rclpy.
"""
from __future__ import annotations

import json
import logging
import socket
import threading
import time
from typing import Callable

log = logging.getLogger("cleaner_bridge")


class BridgeCore:
    def __init__(self, host: str = "127.0.0.1", port: int = 8770, operator_timeout_s: float = 0.6,
                 on_status: Callable[[dict], None] | None = None,
                 on_calibration: Callable[[dict], None] | None = None,
                 on_link: Callable[[dict], None] | None = None,
                 on_event: Callable[[str], None] | None = None):
        self.host, self.port, self.operator_timeout_s = host, port, operator_timeout_s
        self.on_status = on_status or (lambda s: None)
        self.on_calibration = on_calibration or (lambda c: None)
        self.on_link = on_link or (lambda l: None)
        self.on_event = on_event or (lambda e: log.info(e))
        self.status: dict | None = None
        self.calibration: dict | None = None
        self.link = {"state": "no_gateway", "device": "", "rtt_ms": None}
        self._conn: socket.socket | None = None
        self._send_lock = threading.Lock()
        self._pending: dict[int, dict] = {}
        self._pending_cv = threading.Condition()
        self._next_id = 0
        self._last_operator = 0.0
        self._operator_stop_sent = False
        self._stop = threading.Event()
        self._server: socket.socket | None = None
        self._threads: list[threading.Thread] = []

    # ---- lifecycle -------------------------------------------------------------------------------
    def start(self):
        self._server = socket.create_server((self.host, self.port), reuse_port=False)
        self._server.settimeout(0.5)
        self.port = self._server.getsockname()[1]
        for target in (self._accept_loop, self._heartbeat_loop):
            thread = threading.Thread(target=target, daemon=True)
            thread.start()
            self._threads.append(thread)
        return self

    def close(self):
        self._stop.set()
        if self._conn:
            self._conn.close()
        if self._server:
            self._server.close()

    # ---- operator API (called from ROS callbacks) -------------------------------------------------
    def operator_heartbeat(self):
        self._last_operator = time.monotonic()
        self._operator_stop_sent = False

    def operator_present(self) -> bool:
        return time.monotonic() - self._last_operator < self.operator_timeout_s

    def command(self, action: str, arg: int = 1, timeout_s: float = 10.0) -> tuple[bool, str]:
        if self._conn is None:
            return False, "gateway not connected"
        if action in ("start", "resume") and not self.operator_present():
            return False, "no operator heartbeat on /cleaner/heartbeat; refusing to drive"
        with self._pending_cv:
            self._next_id += 1
            cid = self._next_id
        if not self._send({"type": "command", "id": cid, "action": action, "arg": int(arg)}):
            return False, "gateway not connected"
        deadline = time.monotonic() + timeout_s
        with self._pending_cv:
            while cid not in self._pending:
                left = deadline - time.monotonic()
                if left <= 0 or self._conn is None:
                    return False, "no reply from gateway"
                self._pending_cv.wait(left)
            reply = self._pending.pop(cid)
        return bool(reply.get("accepted")), str(reply.get("message", ""))

    # ---- internals ---------------------------------------------------------------------------------
    def _send(self, message: dict) -> bool:
        conn = self._conn
        if conn is None:
            return False
        try:
            with self._send_lock:
                conn.sendall((json.dumps(message) + "\n").encode())
            return True
        except OSError:
            return False

    def _accept_loop(self):
        while not self._stop.is_set():
            try:
                conn, addr = self._server.accept()
            except (socket.timeout, OSError):
                continue
            if self._conn is not None:
                conn.close()            # one gateway (one Pico central) at a time
                continue
            self._conn = conn
            # Handshake: the WSL localhost relay on Windows accepts connections even when nothing
            # listens in WSL yet, so the gateway waits for this line before trusting the link.
            self._send({"type": "welcome"})
            self.on_event(f"gateway connected from {addr[0]}")
            self._read_loop(conn)
            self._conn = None
            self.status = None
            self.link = {"state": "no_gateway", "device": "", "rtt_ms": None}
            self.on_link(self.link)
            with self._pending_cv:
                self._pending_cv.notify_all()
            self.on_event("gateway disconnected")

    def _read_loop(self, conn: socket.socket):
        buffer = b""
        conn.settimeout(0.5)
        while not self._stop.is_set():
            try:
                chunk = conn.recv(65536)
            except socket.timeout:
                continue
            except OSError:
                return
            if not chunk:
                return
            buffer += chunk
            while b"\n" in buffer:
                line, buffer = buffer.split(b"\n", 1)
                if line.strip():
                    try:
                        self._dispatch(json.loads(line))
                    except ValueError:
                        log.warning("bad line from gateway")

    def _dispatch(self, message: dict):
        kind = message.pop("type", None)
        if kind == "status":
            self.status = message
            self.on_status(message)
        elif kind == "calibration":
            self.calibration = message
            self.on_calibration(message)
        elif kind == "link":
            self.link = message
            if message.get("state") != "connected":
                self.status = None
            self.on_link(message)
        elif kind == "result":
            with self._pending_cv:
                self._pending[message.get("id")] = message
                self._pending_cv.notify_all()
        elif kind == "hello":
            self.on_event(f"gateway hello: {message.get('device')} fake={message.get('fake')}")

    def _heartbeat_loop(self):
        while not self._stop.wait(0.25):
            status = self.status
            if not status or not status.get("active"):
                continue
            if self.operator_present():
                self._send({"type": "heartbeat"})
            elif not self._operator_stop_sent:
                self._operator_stop_sent = True
                self.on_event("operator heartbeat lost while driving: sending stop")
                threading.Thread(target=self.command, args=("stop", 1, 3.0), daemon=True).start()
