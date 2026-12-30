"""Pico W cleaner BLE protocol (status v4, calibration v2, signed commands).

Field-for-field port of web-hmi app/pico/auto-ble-client.ts. Keep both in sync.
Pure standard library so it runs on Windows (gateway) and in ROS 2 (bridge).
"""
from __future__ import annotations

import hashlib
import hmac
import struct

SERVICE_UUID = "371cef90-5eb8-476b-b3f3-0e52e54deaa0"


def characteristic(n: int) -> str:
    return f"371cef90-5eb8-476b-b3f3-0e52e54dea0{n}"


CHALLENGE_UUID = characteristic(5)
CONTROL_UUID = characteristic(6)
STATUS_UUID = characteristic(7)
CALIBRATION_UUID = characteristic(8)

OPS = {
    "prepare": 1, "lock_origin": 2, "heartbeat": 5, "stop": 6, "estop": 7, "reset": 8,
    "start": 9, "resume": 10, "diagnose_front": 11, "set_tof_mask": 12, "calib_drive": 13,
    "set_segment": 14, "set_turn90": 15, "set_shift": 16, "set_duty": 17,
    "calib_turn_right": 18, "calib_turn_left": 19, "calib_reverse": 20,
    "set_spray": 21,
}
OP_NAMES = {v: k for k, v in OPS.items()}
MAX_SEGMENTS = 64
MAX_CALIB_DRIVE_TENTHS = 30
ALL_TOF = 0b1111
FAR_MM = 0xFFFF

PHASES = ("idle", "straight", "right", "checkRight", "left", "checkLeft", "blocked", "complete",
          "fault", "shift", "secondRight", "secondLeft", "checkSecond", "around", "checkAround",
          "transit")
DIAGNOSTICS = ("idle", "ok", "address", "initialization", "timeout", "invalid", "bus", "interrupt")
ADDRESS_DETAILS = ("unknown", "defaultActive", "assignedActive", "shutdownLow", "noIdReply",
                   "unexpectedId", "addressWrite", "addressReadback", "finalReadback")
STOP_REASONS = {
    0: "none", 1: "user_stop", 2: "estop", 3: "link_lost_or_heartbeat_timeout", 4: "tof_fault",
    5: "motor_write_failed", 6: "stop_unconfirmed", 7: "interlock", 8: "done",
    9: "tof_recovery_failed",
}


def valid_argument(op: int, arg: int) -> bool:
    if not isinstance(arg, int) or isinstance(arg, bool):
        return False
    if op == OPS["start"]:
        return 1 <= arg <= MAX_SEGMENTS
    if op == OPS["set_tof_mask"]:
        return 0 <= arg <= ALL_TOF
    if op in (OPS["calib_drive"], OPS["calib_reverse"]):
        return 1 <= arg <= MAX_CALIB_DRIVE_TENTHS
    if op == OPS["set_segment"]:
        return 0 <= arg <= 255
    if op == OPS["set_spray"]:
        return arg in (0, 1)
    if op == OPS["set_duty"]:
        return 10 <= arg <= 100
    if op in (OPS["set_turn90"], OPS["set_shift"], OPS["calib_turn_right"], OPS["calib_turn_left"]):
        return 1 <= arg <= 255
    return arg == 1


def sign(nonce: bytes, key: bytes, op: int, arg: int = 1) -> bytes:
    """18-byte control frame: [op, arg, first 16 bytes of HMAC-SHA256(nonce || op || arg)]."""
    if len(nonce) != 16:
        raise ValueError("BLE challenge unavailable")
    if len(key) != 32:
        raise ValueError("pairing key must be 32 bytes")
    if op not in OP_NAMES or not valid_argument(op, arg):
        raise ValueError(f"invalid BLE command op={op} arg={arg}")
    mac = hmac.new(key, bytes(nonce) + bytes([op, arg]), hashlib.sha256).digest()
    return bytes([op, arg]) + mac[:16]


def verify(nonce: bytes, key: bytes, frame: bytes) -> bool:
    if len(frame) != 18 or len(nonce) != 16:
        return False
    mac = hmac.new(key, bytes(nonce) + frame[:2], hashlib.sha256).digest()
    return hmac.compare_digest(mac[:16], frame[2:])


def decode_status(b: bytes) -> dict:
    n = len(b)
    legacy = n == 6 and b[0] == 1
    tof_controls = n == 21 and b[0] == 4
    diagnostic_supported = tof_controls or (n == 11 and b[0] == 3)
    current = diagnostic_supported or (n == 9 and b[0] == 2)
    if not legacy and not current:
        raise ValueError("unsupported Pico BLE status")
    if current and b[6] >= len(PHASES):
        raise ValueError("unknown Pico phase")
    if diagnostic_supported and b[9] >= len(DIAGNOSTICS):
        raise ValueError("unknown Pico diagnostic")
    phase = PHASES[b[6]] if current else "idle"
    diagnostic = DIAGNOSTICS[b[9]] if diagnostic_supported else "idle"
    diagnostic_status = b[10] if diagnostic_supported else 0
    flags = b[1]
    u16 = lambda off: struct.unpack_from("<H", b, off)[0]  # noqa: E731
    return {
        "prepared": bool(flags & 1), "active": bool(flags & 2), "stop_ack": bool(flags & 4),
        "estop": bool(flags & 8), "origin": bool(flags & 16), "water": bool(flags & 32),
        "busy": bool(flags & 64), "segments": b[2], "planned_segments": b[3],
        "sequence": b[4], "accepted": b[5] == 1, "legacy": legacy,
        "calibrated": current and bool(flags & 128), "phase": phase,
        "front_mm": u16(7) if current else 0,
        "diagnostic": diagnostic, "diagnostic_status": diagnostic_status,
        "address_detail": (ADDRESS_DETAILS[diagnostic_status] if diagnostic_status < len(ADDRESS_DETAILS)
                           else "unknown") if diagnostic == "address" else "unknown",
        "tof_mask": b[19] if tof_controls else 0,
        "tof_error_index": b[20] if tof_controls else 0,
        "tof_mm": [u16(11 + 2 * i) for i in range(4)] if tof_controls else [],
    }


def decode_calibration(b: bytes) -> dict:
    n = len(b)
    v2 = n in (32, 33) and b[0] == 2
    if not v2 and (n != 25 or b[0] != 1):
        raise ValueError("unsupported calibration packet")
    mode = b[25] if v2 else 0
    flags = b[1]
    i16 = lambda off: struct.unpack_from("<h", b, off)[0]  # noqa: E731
    u16 = lambda off: struct.unpack_from("<H", b, off)[0]  # noqa: E731
    stop_reason = b[32] if n == 33 else 0
    return {
        "counts_valid": bool(flags & 1), "imu_valid": bool(flags & 2), "battery_valid": bool(flags & 4),
        "driving": bool(flags & 8),
        "spray_enabled": bool(flags & 16), "pump_on": bool(flags & 32),
        "left": struct.unpack_from("<i", b, 2)[0], "right": struct.unpack_from("<i", b, 6)[0],
        "gyro_dps": [i16(10 + 2 * i) / 100 for i in range(3)],
        "accel_g": [i16(16 + 2 * i) / 1000 for i in range(3)],
        "battery_mv": u16(22), "sequence": b[24],
        "timed": mode in (1, 2), "zigzag": mode == 2,
        "shift_ms": u16(30) if mode == 2 else 0,
        "duty_percent": b[26] if v2 else 0,
        "segment_ms": b[27] * 100 if v2 else 0,
        "turn90_ms": u16(28) if v2 else 0,
        "turn180_ms": u16(30) if v2 else 0,
        "stop_reason": stop_reason,
        "stop_reason_text": STOP_REASONS.get(stop_reason, f"code_{stop_reason}"),
    }
