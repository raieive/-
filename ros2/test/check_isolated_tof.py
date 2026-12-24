"""One-shot Windows gateway test. Isolate ALL motor and pump power first.

No TCP upstream, operator heartbeat, reconnect loop or motion commands.
Use --fake to exercise the same flow on a local simulated Pico.
"""
from __future__ import annotations

import argparse
import asyncio
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "gateway"))
import cleaner_protocol as proto  # noqa: E402
from cleaner_gateway import BlePico, Gateway, TcpPico  # noqa: E402


async def find_pico() -> BlePico | None:
    """Refuse ambiguous results. Do not log device addresses."""
    from bleak import BleakScanner

    devices = await BleakScanner.discover(timeout=10, return_adv=True)
    matches = [
        device for device, adv in devices.values()
        if proto.SERVICE_UUID in {uuid.lower() for uuid in adv.service_uuids}
    ]
    print("Matching Pico W devices:", len(matches))
    return BlePico(matches[0].address) if len(matches) == 1 else None


async def check_ranges(gateway: Gateway) -> bool:
    """Require four finite measurements and a separate stop acknowledgement."""
    valid = False
    try:
        before = await asyncio.wait_for(gateway.read_status(), 3)
        if (before["busy"] or before["active"] or before["estop"]
                or len(before["tof_mm"]) != 4):
            print("Initial status unsafe or incompatible. Skipping prepare.")
            return False
        accepted, _ = await asyncio.wait_for(gateway.execute("prepare", 1), 13)
        print("prepare accepted:", accepted)
        if not accepted:
            return False
        for _ in range(5):
            await asyncio.sleep(0.25)
            status = await asyncio.wait_for(gateway.read_status(), 3)
            values = status["tof_mm"]
            print("front/back/left/right (mm):", values,
                  "mask:", status["tof_mask"], "diagnostic:", status["diagnostic"])
            if status["active"] or status["estop"]:
                return False
            valid = (status["prepared"] and status["tof_mask"] == proto.ALL_TOF
                     and len(values) == 4
                     and all(0 < v < proto.FAR_MM for v in values))
    finally:
        # Also try to stop if ranging is rejected or a read fails.
        accepted, _ = await asyncio.wait_for(gateway.execute("stop", 1), 5)
        final = await asyncio.wait_for(gateway.read_status(), 3)
        stopped = (accepted and final["stop_ack"] and not final["active"]
                   and not final["busy"])
        print("stop accepted:", accepted, "stop_ack:", final["stop_ack"],
              "active:", final["active"], "busy:", final["busy"])
    return valid and stopped


async def run(pico: BlePico | TcpPico, key: bytes) -> bool:
    """Use the gateway's normal GATT transactions without opening an upstream."""
    gateway = Gateway(pico, key, ("127.0.0.1", 8770))
    try:
        await asyncio.wait_for(pico.connect(), 25)
        return await check_ranges(gateway)
    finally:
        await asyncio.wait_for(pico.disconnect(), 5)


async def main() -> bool:
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument("--isolated", action="store_true",
                      help="I am present and motor and pump power are physically disconnected")
    mode.add_argument("--fake", type=int, metavar="PORT", help="local simulator port")
    parser.add_argument("--key", required=True, type=Path)
    args = parser.parse_args()
    key = args.key.read_bytes()
    if len(key) != 32:
        parser.error("Expected a 32-byte key")
    pico = await find_pico() if args.isolated else TcpPico("127.0.0.1", args.fake)
    return pico is not None and await run(pico, key)


if __name__ == "__main__":
    try:
        passed = asyncio.run(main())
    except Exception as exc:
        print("Test interrupted:", type(exc).__name__, "Keep power isolated.")
        passed = False
    sys.exit(0 if passed else 1)
