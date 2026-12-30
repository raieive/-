"""ROS 2 node around BridgeCore.

Publishes
  /cleaner/status            cleaner_interfaces/CleanerStatus   every Pico status (~6 Hz) and link change
  /cleaner/tof/{front,back,left,right}  sensor_msgs/Range       REP 117: +inf out of range, nan no reading
  /cleaner/status_raw        std_msgs/UInt8MultiArray           raw characteristic 07 (web console decodes it)
  /cleaner/calibration_raw   std_msgs/UInt8MultiArray           raw characteristic 08
Subscribes
  /cleaner/heartbeat         std_msgs/Empty   operator presence; publish at >= 4 Hz while driving
Service
  /cleaner/command           cleaner_interfaces/CleanerCommand
Parameters
  listen_host (127.0.0.1), listen_port (8770), operator_timeout_s (0.6)
"""
from __future__ import annotations

import math

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import Range
from std_msgs.msg import Empty, UInt8MultiArray

from cleaner_interfaces.msg import CleanerStatus
from cleaner_interfaces.srv import CleanerCommand

from .core import BridgeCore

TOF_NAMES = ("front", "back", "left", "right")


class CleanerBridge(Node):
    def __init__(self):
        super().__init__("cleaner_bridge")
        host = self.declare_parameter("listen_host", "127.0.0.1").value
        port = self.declare_parameter("listen_port", 8770).value
        timeout = self.declare_parameter("operator_timeout_s", 0.6).value
        group = ReentrantCallbackGroup()
        self.status_pub = self.create_publisher(CleanerStatus, "/cleaner/status", 10)
        self.raw_pub = self.create_publisher(UInt8MultiArray, "/cleaner/status_raw", 10)
        self.calib_raw_pub = self.create_publisher(UInt8MultiArray, "/cleaner/calibration_raw", 10)
        self.tof_pubs = [self.create_publisher(Range, f"/cleaner/tof/{n}", 10) for n in TOF_NAMES]
        self.core = BridgeCore(host, port, timeout, on_status=self.on_status, on_calibration=self.on_calibration,
                               on_link=lambda _l: self.publish_status(), on_event=self.get_logger().info).start()
        self.create_subscription(Empty, "/cleaner/heartbeat", lambda _m: self.core.operator_heartbeat(), 10,
                                 callback_group=group)
        self.create_service(CleanerCommand, "/cleaner/command", self.on_command, callback_group=group)
        # Publish at least 1 Hz so subscribers also see "no_gateway" / "lost" states.
        self.create_timer(1.0, self.publish_status, callback_group=group)
        self.get_logger().info(f"waiting for the Windows gateway on {host}:{self.core.port}")

    def on_command(self, request, response):
        response.accepted, response.message = self.core.command(request.action, request.arg)
        self.get_logger().info(f"{request.action}({request.arg}) -> {response.accepted} {response.message}")
        return response

    def on_calibration(self, calibration: dict):
        self.calib_raw_pub.publish(UInt8MultiArray(data=list(bytes.fromhex(calibration["raw"]))))

    def on_status(self, status: dict):
        self.raw_pub.publish(UInt8MultiArray(data=list(bytes.fromhex(status["raw"]))))
        stamp = self.get_clock().now().to_msg()
        mask = status.get("tof_mask", 0)
        for i, (pub, mm) in enumerate(zip(self.tof_pubs, status.get("tof_mm", []))):
            r = Range()
            r.header.stamp = stamp
            r.header.frame_id = f"tof_{TOF_NAMES[i]}"
            r.radiation_type = Range.INFRARED
            r.field_of_view = math.radians(25.0)     # VL53L0X
            r.min_range, r.max_range = 0.03, 2.0
            r.range = math.inf if mm == 0xFFFF else math.nan if (mm == 0 or not mask & (1 << i)) else mm / 1000.0
            pub.publish(r)
        self.publish_status()

    def publish_status(self):
        s, c, link = self.core.status or {}, self.core.calibration or {}, self.core.link
        m = CleanerStatus()
        m.stamp = self.get_clock().now().to_msg()
        m.link_state = str(link.get("state", "no_gateway"))
        m.device = str(link.get("device", ""))
        m.rtt_ms = int(link.get("rtt_ms") or 0)
        m.prepared, m.active, m.stop_ack = bool(s.get("prepared")), bool(s.get("active")), bool(s.get("stop_ack"))
        m.estop, m.origin_locked, m.busy = bool(s.get("estop")), bool(s.get("origin")), bool(s.get("busy"))
        m.timing_set = bool(s.get("calibrated"))
        m.operator_present = self.core.operator_present()
        m.phase = str(s.get("phase", "idle"))
        m.lanes_done, m.lanes_planned = int(s.get("segments", 0)), int(s.get("planned_segments", 0))
        m.tof_mm = [int(v) for v in (s.get("tof_mm") or [0, 0, 0, 0])]
        m.tof_mask, m.tof_error_index = int(s.get("tof_mask", 0)), int(s.get("tof_error_index", 0))
        m.zigzag_firmware = bool(c.get("zigzag"))
        m.battery_mv, m.duty_percent = int(c.get("battery_mv", 0)), int(c.get("duty_percent", 0))
        m.spray_enabled, m.pump_on = bool(c.get("spray_enabled")), bool(c.get("pump_on"))
        m.turn90_ms, m.shift_ms = int(c.get("turn90_ms", 0)), int(c.get("shift_ms", 0))
        m.stop_reason, m.stop_reason_text = int(c.get("stop_reason", 0)), str(c.get("stop_reason_text", "none"))
        self.status_pub.publish(m)

    def destroy_node(self):
        self.core.close()
        super().destroy_node()


def main():
    rclpy.init()
    node = CleanerBridge()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
