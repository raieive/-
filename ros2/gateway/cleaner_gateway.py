"""Windows-side gateway: Pico W (BLE, Wi-Fi or simulated) <-> ROS 2 bridge node (TCP, JSON lines).

WSL 2 cannot use the laptop's Bluetooth, so this process runs on Windows. It holds the pairing
key, signs every command, verifies that the Pico accepted it, and streams status upstream.
The key never leaves this process.

Safety rules (same as the web console):
  * stop / estop jump the queue; if the link is busy for 300 ms the gateway disconnects, which
    makes the Pico stop on its own (link_lost).
  * heartbeats are only forwarded from upstream; the gateway never invents them, so if ROS or the
    operator goes away the Pico's 1 s heartbeat timeout stops it.
  * when the upstream connection drops while the Pico is driving, the gateway sends stop.

Usage:
  python cleaner_gateway.py --key ble-auto-key.bin                 # real Pico over BLE
  python cleaner_gateway.py --key ble-auto-key.bin --wifi            # real Pico over Wi-Fi (auto-discover)
  python cleaner_gateway.py --key ble-auto-key.bin --wifi 172.20.10.5  # real Pico over Wi-Fi, known IP
  python cleaner_gateway.py --key test.bin --fake 127.0.0.1:8771   # simulated Pico (sim/fake-pico.mjs)
Upstream defaults to 127.0.0.1:8770 (the bridge node in WSL; Windows localhost reaches WSL).
"""
from __future__ import annotations

import argparse
import asyncio
import json
import logging
import socket
import time
from pathlib import Path

import cleaner_protocol as proto

log = logging.getLogger("gateway")
RETRY_DELAYS = (1, 2, 3, 5, 8)
STATUS_REFRESH_S = 0.3  # read status inside a heartbeat when the last one is older than this


class PicoLost(Exception):
    pass


class TcpPico:
    """Simulated Pico (sim/fake-pico.mjs) with the same read/write surface as GATT."""

    fake = True
    timeout_s = 3.0

    def __init__(self, host: str, port: int):
        self.host, self.port = host, port
        self.name = f"fake-pico {host}:{port}"
        self._reader = self._writer = None
        self._id = 0
        self._lock = asyncio.Lock()
        self.connected = False

    async def connect(self):
        self._reader, self._writer = await asyncio.wait_for(asyncio.open_connection(self.host, self.port), 3)
        sock = self._writer.get_extra_info("socket")
        if sock is not None:
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.connected = True

    async def _call(self, message: dict) -> dict:
        if not self.connected:
            raise PicoLost("not connected")
        async with self._lock:
            self._id += 1
            message["id"] = self._id
            try:
                self._writer.write((json.dumps(message) + "\n").encode())
                await self._writer.drain()
                line = await asyncio.wait_for(self._reader.readline(), self.timeout_s)
            except (OSError, asyncio.TimeoutError) as error:
                self.connected = False
                raise PicoLost(str(error)) from error
            if not line:
                self.connected = False
                raise PicoLost("simulated link closed")
            reply = json.loads(line)
            if "error" in reply:
                raise RuntimeError(reply["error"])
            return reply

    async def read(self, char: str) -> bytes:
        return bytes.fromhex((await self._call({"op": "read", "char": char}))["hex"])

    async def write_control(self, frame: bytes):
        await self._call({"op": "write", "char": "control", "hex": frame.hex()})

    async def sim(self, action: str, **extra) -> dict:
        return await self._call({"op": "sim", "action": action, **extra})

    async def disconnect(self):
        self.connected = False
        if self._writer:
            self._writer.close()


DISCOVERY_PORT = 8772


def broadcast_addresses() -> list[str]:
    """255.255.255.255 plus the /24 and /28 broadcasts of every local IPv4 (iPhone hotspots are /28)."""
    found = ["255.255.255.255"]
    try:
        local = {info[4][0] for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET)}
    except OSError:
        local = set()
    for ip in sorted(local):
        if ip.startswith("127."):
            continue
        a, b, c, d = (int(x) for x in ip.split("."))
        found += [f"{a}.{b}.{c}.255", f"{a}.{b}.{c}.{d | 15}"]
    return list(dict.fromkeys(found))


def discover(timeout: float = 1.5) -> tuple[str, int, str] | None:
    """Ask on UDP 8772 who is a cleaner; the Pico answers 'CLEANER <name> <tcp port>'."""
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        sock.bind(("", 0))
        for address in broadcast_addresses():
            try:
                sock.sendto(b"CLEANER?", (address, DISCOVERY_PORT))
            except OSError:
                pass
        deadline = time.monotonic() + timeout
        while (left := deadline - time.monotonic()) > 0:
            sock.settimeout(left)
            try:
                data, (host, _) = sock.recvfrom(64)
            except (socket.timeout, OSError):
                return None
            parts = data.decode(errors="replace").split()
            if len(parts) == 3 and parts[0] == "CLEANER" and parts[2].isdigit():
                return host, int(parts[2]), parts[1]
    return None


class WifiPico(TcpPico):
    """Real Pico W on the same network (firmware built with CLEANER_WIFI_FILE). Same requests as the
    simulator; the Pico checks the same HMAC, and closing the socket stops it like a BLE disconnect."""

    fake = False
    timeout_s = 1.5

    def __init__(self, host: str | None = None, port: int = 8771):
        super().__init__(host or "", port)
        self.fixed = host is not None
        self.name = f"Pico Wi-Fi {host or '(searching)'}"

    async def connect(self):
        if not self.fixed:
            found = await asyncio.get_running_loop().run_in_executor(None, discover)
            if found is None:
                raise PicoLost("no Pico answered on Wi-Fi (same network? hotspot 'Maximize Compatibility' on?)")
            self.host, self.port, board = found
            self.name = f"{board} Wi-Fi {self.host}"
        await super().connect()


class BlePico:
    """Real Pico W through the Windows Bluetooth stack (bleak)."""

    UUIDS = {"challenge": proto.CHALLENGE_UUID, "status": proto.STATUS_UUID,
             "calibration": proto.CALIBRATION_UUID}

    def __init__(self, address: str | None = None):
        self.address = address
        self.name = "Pico"
        self.client = None
        self.connected = False

    async def connect(self):
        from bleak import BleakClient, BleakScanner

        if self.address:
            device = await BleakScanner.find_device_by_address(self.address, timeout=10)
        else:
            device = await BleakScanner.find_device_by_filter(
                lambda d, adv: proto.SERVICE_UUID in [u.lower() for u in adv.service_uuids], timeout=10)
        if device is None:
            raise PicoLost("Pico not found (is Bluetooth on and the Pico powered?)")
        self.name = device.name or device.address

        def gone(_client):
            self.connected = False

        self.client = BleakClient(device, disconnected_callback=gone)
        await self.client.connect()
        self.connected = True

    async def read(self, char: str) -> bytes:
        if not self.connected:
            raise PicoLost("not connected")
        try:
            return bytes(await self.client.read_gatt_char(self.UUIDS[char]))
        except Exception as error:  # bleak raises several types on link loss
            if not self.client.is_connected:
                self.connected = False
                raise PicoLost(str(error)) from error
            raise

    async def write_control(self, frame: bytes):
        if not self.connected:
            raise PicoLost("not connected")
        await self.client.write_gatt_char(proto.CONTROL_UUID, frame, response=True)

    async def disconnect(self):
        self.connected = False
        if self.client:
            await self.client.disconnect()


class Gateway:
    def __init__(self, pico, key: bytes, upstream: tuple[str, int], poll_s: float = 0.16):
        self.pico, self.key, self.upstream_addr, self.poll_s = pico, key, upstream, poll_s
        self.status: dict | None = None
        self.gatt = asyncio.Lock()          # one GATT transaction at a time
        self.upstream_writer = None
        self.link_state = "connecting"
        self.rtt_ms = None
        self.stopping = False

    # ---- upstream (ROS 2 bridge) -------------------------------------------------------------
    def emit(self, message: dict):
        if self.upstream_writer is None:
            return
        try:
            self.upstream_writer.write((json.dumps(message) + "\n").encode())
        except OSError:
            pass

    def emit_link(self):
        self.emit({"type": "link", "state": self.link_state, "device": self.pico.name, "rtt_ms": self.rtt_ms})

    async def upstream_loop(self):
        host, port = self.upstream_addr
        while True:
            try:
                reader, writer = await asyncio.open_connection(host, port)
            except OSError:
                await asyncio.sleep(1)
                continue
            try:
                first = json.loads(await asyncio.wait_for(reader.readline(), 2) or b"{}")
            except (asyncio.TimeoutError, OSError, ValueError):
                first = {}
            if first.get("type") != "welcome":
                # WSL's Windows-side relay accepts before the bridge listens: retry until it answers.
                writer.close()
                await asyncio.sleep(1)
                continue
            log.info("connected to ROS 2 bridge at %s:%s", host, port)
            self.upstream_writer = writer
            self.emit({"type": "hello", "device": self.pico.name, "fake": getattr(self.pico, "fake", False)})
            self.emit_link()
            try:
                while line := await reader.readline():
                    message = json.loads(line)
                    if message.get("type") == "heartbeat":
                        asyncio.create_task(self.heartbeat())
                    elif message.get("type") == "command":
                        asyncio.create_task(self.run_command(message))
            except (OSError, ValueError) as error:
                log.warning("upstream error: %s", error)
            self.upstream_writer = None
            writer.close()
            log.warning("ROS 2 bridge connection lost")
            if self.status and self.status["active"]:
                log.warning("Pico is driving with no operator: sending stop")
                await self.execute("stop", 1)
            await asyncio.sleep(1)

    async def run_command(self, message: dict):
        accepted, text = await self.execute(message.get("action", ""), message.get("arg", 1))
        self.emit({"type": "result", "id": message.get("id"), "accepted": accepted, "message": text})

    # ---- Pico ------------------------------------------------------------------------------------
    async def read_status(self) -> dict:
        start = time.perf_counter()
        raw = await self.pico.read("status")
        self.rtt_ms = round((time.perf_counter() - start) * 1000)
        status = proto.decode_status(raw)
        self.status = status
        self.status_at = time.monotonic()
        self.emit({"type": "status", "raw": raw.hex(), "t": time.time(), **status})
        return status

    async def send(self, op: int, arg: int):
        nonce = await self.pico.read("challenge")
        await self.pico.write_control(proto.sign(nonce, self.key, op, arg))

    async def heartbeat(self):
        # Fire-and-forget like the firmware (no sequence bump). Skip if a transaction is running.
        if not self.pico.connected or self.gatt.locked():
            return
        async with self.gatt:
            try:
                await self.send(proto.OPS["heartbeat"], 1)
                # 2026-12-28: on slow BLE the 250 ms heartbeats keep the link busy, so the poll loop
                # never gets a turn and the console sees stale status. Refresh it here when it is old.
                if time.monotonic() - getattr(self, "status_at", 0.0) > STATUS_REFRESH_S:
                    await self.read_status()
            except (PicoLost, RuntimeError) as error:
                log.warning("heartbeat failed: %s", error)

    async def execute(self, action: str, arg) -> tuple[bool, str]:
        op = proto.OPS.get(action)
        if op is None or op == proto.OPS["heartbeat"]:
            return False, f"unknown action {action!r}"
        try:
            arg = int(arg)
        except (TypeError, ValueError):
            return False, "argument must be an integer"
        if not proto.valid_argument(op, arg):
            return False, f"invalid argument {arg} for {action}"
        if not self.pico.connected:
            return False, "Pico not connected"
        stopping = action in ("stop", "estop")
        try:
            await asyncio.wait_for(self.gatt.acquire(), 0.3 if stopping else 0.5)
        except asyncio.TimeoutError:
            if stopping:
                log.error("link busy during %s: disconnecting so the Pico stops", action)
                await self.pico.disconnect()
                return False, "link busy; disconnected so the Pico stops (link_lost)"
            return False, "link busy"
        try:
            before = await self.read_status()
            if not stopping:
                # set_spray（噴水總開關）運轉中與急停時也可切換。
                if before["busy"] or (before["active"] and action not in ("resume", "set_spray")) or \
                        (before["estop"] and action not in ("reset", "set_spray")):
                    return False, "Pico is busy, driving or in e-stop"
                if action == "start" and not (before["prepared"] and before["origin"] and before["calibrated"]
                                              and before["stop_ack"] and before["front_mm"]):
                    return False, "start needs prepare, lock_origin, timing settings and a front ToF reading"
            await self.send(op, arg)
            deadline = time.monotonic() + (8.5 if action == "prepare" else 1.5 if stopping else 4.5)
            while time.monotonic() < deadline:
                status = await self.read_status()
                if status["sequence"] == (before["sequence"] + 1) & 255:
                    return status["accepted"], "accepted" if status["accepted"] else "rejected by Pico"
                await asyncio.sleep(0.04)
            if stopping:
                await self.pico.disconnect()
                return False, "no stop confirmation; disconnected so the Pico stops"
            return False, "timed out waiting for the Pico"
        except PicoLost as error:
            return False, f"Pico link lost: {error}"
        except Exception as error:  # 2026-12-30: GATT/Wi-Fi write refused etc. must still answer upstream
            log.warning("%s failed: %s", action, error)
            if stopping:
                await self.pico.disconnect()
                return False, f"stop failed ({error}); disconnected so the Pico stops"
            return False, f"rejected: {error}"
        finally:
            if self.gatt.locked():
                self.gatt.release()

    async def pico_loop(self):
        attempt = 0
        while True:
            self.link_state = "connecting" if attempt == 0 else "reconnecting"
            self.emit_link()
            try:
                await self.pico.connect()
            except Exception as error:  # scanner / socket errors
                delay = RETRY_DELAYS[min(attempt, len(RETRY_DELAYS) - 1)]
                log.warning("Pico connect failed (%s); retry in %ss", error, delay)
                attempt += 1
                await asyncio.sleep(delay)
                continue
            attempt = 0
            self.link_state = "connected"
            log.info("connected to %s", self.pico.name)
            self.emit_link()
            tick = 0
            try:
                while self.pico.connected:
                    if not self.gatt.locked():
                        async with self.gatt:
                            await self.read_status()
                            if tick % 6 == 0:
                                raw = await self.pico.read("calibration")
                                self.emit({"type": "calibration", "raw": raw.hex(), **proto.decode_calibration(raw)})
                    tick += 1
                    await asyncio.sleep(self.poll_s)
            except (PicoLost, RuntimeError, ValueError) as error:
                log.warning("Pico link: %s", error)
            self.link_state = "lost"
            self.status = None
            self.emit_link()
            await asyncio.sleep(1)

    async def run(self):
        await asyncio.gather(self.pico_loop(), self.upstream_loop())


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--key", required=True, help="32-byte pairing file matching the UF2")
    parser.add_argument("--fake", metavar="HOST:PORT", help="use the simulated Pico instead of BLE")
    parser.add_argument("--wifi", nargs="?", const="", metavar="HOST[:PORT]",
                        help="use the real Pico over Wi-Fi; without HOST, find it by UDP broadcast")
    parser.add_argument("--address", help="BLE address of the Pico (default: scan by service UUID)")
    parser.add_argument("--upstream", default="127.0.0.1:8770", help="ROS 2 bridge HOST:PORT")
    parser.add_argument("-v", "--verbose", action="store_true")
    a = parser.parse_args()
    logging.basicConfig(level=logging.DEBUG if a.verbose else logging.INFO,
                        format="%(asctime)s %(name)s %(levelname)s %(message)s")
    key = Path(a.key).read_bytes()
    if len(key) != 32:
        raise SystemExit("pairing key must be 32 bytes")
    if a.fake:
        host, port = a.fake.rsplit(":", 1)
        pico = TcpPico(host, int(port))
    elif a.wifi is not None:
        host, _, port = a.wifi.partition(":")
        pico = WifiPico(host or None, int(port or 8771))
    else:
        pico = BlePico(a.address)
    host, port = a.upstream.rsplit(":", 1)
    asyncio.run(Gateway(pico, key, (host, int(port))).run())


if __name__ == "__main__":
    main()
