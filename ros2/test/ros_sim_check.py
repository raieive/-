"""Check the real ROS 2 stack against the simulated Pico.

Windows:  node ros2/sim/fake-pico.mjs --key test.bin --port 8771 --speed 10
          python ros2/gateway/cleaner_gateway.py --key test.bin --fake 127.0.0.1:8771
WSL:      ros2 launch cleaner_bridge bridge.launch.py rosbridge:=false
          python3 ros2/test/ros_sim_check.py
(ros2/test/run_ros_sim.ps1 starts all of it from Windows.)

Exit code 0 when every check passes.
"""
from __future__ import annotations

import math
import sys
import threading
import time

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import Range
from std_msgs.msg import Empty, UInt8MultiArray

from cleaner_interfaces.msg import CleanerStatus
from cleaner_interfaces.srv import CleanerCommand

results: list[tuple[str, bool, str]] = []


def check(name, ok, detail=""):
    results.append((name, bool(ok), detail))
    print(f"{'PASS' if ok else 'FAIL'}  {name}  {detail}", flush=True)


class Checker(Node):
    def __init__(self):
        super().__init__("cleaner_sim_check")
        self.status: CleanerStatus | None = None
        self.phases: list[str] = []
        self.raw_count = 0
        self.front: Range | None = None
        self.beat = True
        self.create_subscription(CleanerStatus, "/cleaner/status", self.on_status, 10)
        self.create_subscription(UInt8MultiArray, "/cleaner/status_raw", lambda m: setattr(self, "raw_count", self.raw_count + 1), 10)
        self.create_subscription(Range, "/cleaner/tof/front", lambda m: setattr(self, "front", m), 10)
        self.hb = self.create_publisher(Empty, "/cleaner/heartbeat", 10)
        # WSL can step wall time backwards. Measure operator intervals on the
        # same steady time base as the bridge watchdog, still at 5 Hz.
        self.create_timer(
            0.2, self.publish_heartbeat, clock=Clock(clock_type=ClockType.STEADY_TIME)
        )
        self.cli = self.create_client(CleanerCommand, "/cleaner/command")

    def publish_heartbeat(self) -> None:
        if self.beat:
            self.hb.publish(Empty())

    def on_status(self, m: CleanerStatus):
        self.status = m
        if not self.phases or self.phases[-1] != m.phase:
            self.phases.append(m.phase)

    def command(self, action, arg=1, timeout=15.0):
        req = CleanerCommand.Request(action=action, arg=arg)
        future = self.cli.call_async(req)
        deadline = time.monotonic() + timeout
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.02)
        if not future.done():
            return False, "service timeout"
        r = future.result()
        return r.accepted, r.message


def wait(pred, timeout, step=0.05):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if pred():
            return True
        time.sleep(step)
    return bool(pred())


def main():
    rclpy.init()
    node = Checker()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    try:
        check("service /cleaner/command available", node.cli.wait_for_service(timeout_sec=15))
        ok = wait(lambda: node.status and node.status.link_state == "connected" and node.status.zigzag_firmware, 20)
        check("status: gateway + simulated Pico connected, zigzag firmware",
              ok, f"link={node.status.link_state if node.status else None}")
        check("raw status frames published", wait(lambda: node.raw_count > 3, 5), f"count={node.raw_count}")

        accepted, msg = node.command("prepare")
        check("prepare accepted", accepted, msg)
        ok = wait(lambda: node.front is not None and not math.isnan(node.front.range), 3)
        check("ToF published as sensor_msgs/Range", ok, f"front={node.front.range if node.front else None} m")
        accepted, msg = node.command("lock_origin")
        check("lock_origin accepted", accepted, msg)
        check("operator_present reported", wait(lambda: node.status.operator_present, 2))
        node.phases.clear()
        accepted, msg = node.command("start", 64)
        check("start accepted", accepted, msg)
        done = wait(lambda: node.status.phase == "complete" and not node.status.active, 150, 0.1)
        wait(lambda: node.status.stop_reason_text == "done", 3)
        check("full zigzag completes over ROS 2", done and node.status.stop_reason_text == "done",
              f"lanes={node.status.lanes_done} phases={len(node.phases)} reason={node.status.stop_reason_text}")

        # E-stop through the service.
        for action, arg in (("prepare", 1), ("lock_origin", 1), ("start", 64)):
            node.command(action, arg)
        time.sleep(2)
        accepted, msg = node.command("estop")
        check("estop latched while driving", accepted and wait(lambda: node.status.estop and not node.status.active, 2), msg)
        refused, msg = node.command("start", 64)
        check("start refused during estop", not refused, msg)
        accepted, msg = node.command("reset")
        check("reset clears estop", accepted and wait(lambda: not node.status.estop, 2), msg)

        # Operator heartbeat stops.
        for action, arg in (("prepare", 1), ("lock_origin", 1), ("start", 64)):
            node.command(action, arg)
        wait(lambda: node.status.active, 3)
        node.beat = False
        t0 = time.monotonic()
        stopped = wait(lambda: not node.status.active, 3)
        check("operator heartbeat lost: robot stops", stopped and time.monotonic() - t0 < 1.8,
              f"after {time.monotonic() - t0:.2f}s")
        time.sleep(0.5)
        refused, msg = node.command("start", 64)
        check("start refused with no operator", not refused, msg)
    finally:
        node.beat = False
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()
    failed = [r for r in results if not r[1]]
    print(f"\n{len(results) - len(failed)}/{len(results)} passed", flush=True)
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
