"""End-to-end test without hardware or ROS: fake Pico (Node) <-> gateway (Python) <-> BridgeCore.

    python ros2/test/test_bridge_e2e.py [--node PATH_TO_NODE]

BridgeCore is the same code the ROS 2 node runs; here the test plays the operator (heartbeats,
service calls) instead of ROS. Needs Node.js 24 (for the demo Pico) and Python 3.10+.
"""
from __future__ import annotations

import argparse
import json
import os
import shutil
import socket
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "gateway"))
sys.path.insert(0, str(ROOT / "src" / "cleaner_bridge"))
import cleaner_protocol as proto  # noqa: E402
from cleaner_bridge.core import BridgeCore  # noqa: E402

RESULTS: list[tuple[str, bool, str]] = []


def check(name: str, ok: bool, detail: str = ""):
    RESULTS.append((name, ok, detail))
    print(f"{'PASS' if ok else 'FAIL'}  {name}  {detail}", flush=True)


def wait(pred, timeout: float, step: float = 0.05):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        value = pred()
        if value:
            return value
        time.sleep(step)
    return pred()


def free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


class Sim:
    """Test-control connection to the fake Pico (place robot, simulate BLE drop)."""

    def __init__(self, port: int):
        self.sock = socket.create_connection(("127.0.0.1", port))
        self.file = self.sock.makefile("rw")
        self.n = 0

    def __call__(self, action: str, **extra) -> dict:
        self.n += 1
        self.file.write(json.dumps({"id": self.n, "op": "sim", "action": action, **extra}) + "\n")
        self.file.flush()
        return json.loads(self.file.readline())


class Operator:
    """Plays the ROS operator: publishes /cleaner/heartbeat at 5 Hz while enabled."""

    def __init__(self, core: BridgeCore):
        self.core, self.enabled = core, True
        self._stop = threading.Event()
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        while True:
            if self.enabled:
                self.core.operator_heartbeat()
            if self._stop.wait(0.2):
                return

    def close(self):
        self._stop.set()


def protocol_tests():
    key, nonce = os.urandom(32), os.urandom(16)
    frame = proto.sign(nonce, key, proto.OPS["start"], 12)
    check("protocol: signed frame verifies", proto.verify(nonce, key, frame) and len(frame) == 18)
    check("protocol: wrong key rejected", not proto.verify(nonce, os.urandom(32), frame))
    check("protocol: replayed nonce rejected", not proto.verify(os.urandom(16), key, frame))
    bad = [(proto.OPS["start"], 0), (proto.OPS["start"], 65), (proto.OPS["set_duty"], 5), (proto.OPS["stop"], 2),
           (proto.OPS["set_spray"], 2)]
    check("protocol: out-of-range arguments refused", all(not proto.valid_argument(o, a) for o, a in bad))


def start_cycle(core: BridgeCore, sim: Sim, where: str, lanes: int = 64) -> tuple[bool, str]:
    wait(lambda: core.status and not core.status["active"], 5)
    sim("place", where=where)
    for action, arg in (("prepare", 1), ("lock_origin", 1), ("start", lanes)):
        ok, text = core.command(action, arg)
        if not ok:
            return False, f"{action}: {text}"
    return True, "started"


def run(node: str):
    protocol_tests()
    tmp = Path(tempfile.mkdtemp(prefix="cleaner-e2e-"))
    key_file = tmp / "key.bin"
    key_file.write_bytes(os.urandom(32))
    pico_port, bridge_port = free_port(), free_port()
    procs = []
    core = None
    try:
        procs.append(subprocess.Popen([node, str(ROOT / "sim" / "fake-pico.mjs"), "--key", str(key_file),
                                       "--port", str(pico_port), "--speed", "10"],
                                      stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True))
        if "listening" not in (procs[0].stdout.readline() or ""):
            raise RuntimeError("fake Pico did not start")
        events: list[str] = []
        core = BridgeCore(port=bridge_port, on_event=events.append).start()
        gateway_log = open(tmp / "gateway.log", "w")
        procs.append(subprocess.Popen([sys.executable, str(ROOT / "gateway" / "cleaner_gateway.py"),
                                       "--key", str(key_file), "--fake", f"127.0.0.1:{pico_port}",
                                       "--upstream", f"127.0.0.1:{bridge_port}"],
                                      stdout=gateway_log, stderr=subprocess.STDOUT))
        connected = wait(lambda: core.link.get("state") == "connected" and core.status, 15)
        check("link: gateway and simulated Pico connected", bool(connected), core.link.get("device", ""))
        sim = Sim(pico_port)
        ok, text = start_cycle(core, sim, "middle")
        check("safety: start refused with no operator heartbeat", not ok and core.status and not core.status["active"], text)
        operator = Operator(core)
        time.sleep(0.3)
        wait(lambda: core.calibration, 3)
        check("status: zigzag firmware reported", bool(core.calibration and core.calibration["zigzag"]))

        # 1. Full zigzag from three start positions.
        for where in ("middle", "edge", "corner"):
            ok, text = start_cycle(core, sim, where)
            phases: list[str] = []

            def done():
                s = core.status
                if s and (not phases or phases[-1] != s["phase"]):
                    phases.append(s["phase"])
                return s and not s["active"] and len(phases) > 1

            finished = ok and wait(done, 120, 0.1)
            reason = core.calibration["stop_reason_text"] if core.calibration else "?"
            wait(lambda: core.calibration and core.calibration["stop_reason_text"] == "done", 2)
            reason = core.calibration["stop_reason_text"]
            check(f"zigzag from {where}: completes", bool(finished) and core.status["phase"] == "complete" and reason == "done",
                  f"{text}; lanes={core.status['segments']} reason={reason} phases={len(phases)}")

        # 2. E-stop while driving latches; start refused; reset clears it.
        #    Before that: the spray master switch toggles while driving and the pump follows motion.
        ok, text = start_cycle(core, sim, "middle")
        check("spray: off by default, pump stays off", ok and not core.calibration["spray_enabled"] and
              not core.calibration["pump_on"])
        on, msg = core.command("set_spray", 1)
        pumped = on and wait(lambda: core.calibration["spray_enabled"] and core.calibration["pump_on"], 4, 0.05)
        check("spray: switch accepted while driving and the pump runs", bool(pumped), msg)
        off, msg = core.command("set_spray", 0)
        check("spray: switch off stops the pump while driving",
              off and wait(lambda: not core.calibration["spray_enabled"] and not core.calibration["pump_on"], 2, 0.05)
              and core.status["active"], msg)
        time.sleep(1)
        accepted, msg = core.command("estop")
        time.sleep(0.3)
        s = core.status
        check("estop: accepted and latched while driving", ok and accepted and s["estop"] and not s["active"], msg)
        refused, msg2 = core.command("prepare")
        check("estop: prepare refused until reset", not refused, msg2)
        accepted, msg3 = core.command("reset")
        check("estop: reset accepted, robot stays parked", accepted and not core.status["estop"] and not core.status["active"], msg3)

        # 3. Operator heartbeat lost: the bridge stops the robot within about 1 s.
        ok, text = start_cycle(core, sim, "middle")
        time.sleep(1.5)
        operator.enabled = False
        t0 = time.monotonic()
        stopped = wait(lambda: core.status and not core.status["active"], 3)
        elapsed = time.monotonic() - t0
        wait(lambda: core.calibration and core.calibration["stop_reason"] in (1, 3), 2)
        check("operator silent: robot stopped", ok and bool(stopped) and elapsed < 1.5,
              f"after {elapsed:.2f}s reason={core.calibration['stop_reason_text']}")
        operator.enabled = True
        time.sleep(0.3)               # let a fresh operator heartbeat arrive before driving again

        # 4. ROS side vanishes while driving: the gateway sends stop.
        ok, text = start_cycle(core, sim, "middle")
        time.sleep(1.5)
        before = sim("stats")["stats"]["executed"].get(str(proto.OPS["stop"]), 0)
        core._conn.shutdown(socket.SHUT_RDWR)          # simulate the bridge node crashing
        time.sleep(2.5)
        after = sim("stats")["stats"]["executed"].get(str(proto.OPS["stop"]), 0)
        back = wait(lambda: core.link.get("state") == "connected" and core.status, 10)
        check("bridge lost: gateway stopped the robot", ok and after == before + 1 and bool(back) and not core.status["active"],
              f"{text}; stop commands executed {before}->{after}")

        # 5. BLE drop while driving: the Pico stops (link_lost), gateway reconnects, no auto-resume.
        ok, text = start_cycle(core, sim, "middle")
        time.sleep(1.5)
        sim("drop")
        wait(lambda: core.link.get("state") != "connected", 3)
        back = wait(lambda: core.link.get("state") == "connected" and core.status, 15)
        wait(lambda: core.calibration and core.calibration["stop_reason"] == 3, 3)
        time.sleep(1.0)
        s = core.status
        check("BLE drop: stops with link_lost, reconnects, stays parked",
              ok and bool(back) and not s["active"] and core.calibration["stop_reason"] == 3,
              f"reason={core.calibration['stop_reason_text']}")

        # 6. Commands with bad arguments never reach the Pico.
        writes = sim("stats")["stats"]["writes"]
        bad_ok, bad_msg = core.command("start", 0)
        check("validation: start 0 lanes refused locally", not bad_ok and sim("stats")["stats"]["writes"] == writes, bad_msg)

        stats = sim("stats")["stats"]
        check("security: no command rejected for a bad signature", stats["rejectedSignatures"] == 0, json.dumps(stats))
        operator.close()
    finally:
        if core:
            core.close()
        for p in procs:
            p.terminate()
        for p in procs:
            try:
                p.wait(5)
            except subprocess.TimeoutExpired:
                p.kill()
        shutil.rmtree(tmp, ignore_errors=True)

    failed = [r for r in RESULTS if not r[1]]
    print(f"\n{len(RESULTS) - len(failed)}/{len(RESULTS)} passed")
    return 1 if failed else 0


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--node", default=shutil.which("node") or "node")
    sys.exit(run(parser.parse_args().node))
