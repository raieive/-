"""Gateway interoperability checks against a disposable local fake-pico."""
from __future__ import annotations

import asyncio
import os
import tempfile
import unittest
from pathlib import Path
from unittest.mock import AsyncMock

from check_isolated_tof import TcpPico, check_ranges, proto


class FakePicoTest(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self) -> None:
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.key = os.urandom(32)
        path = Path(temp.name) / "test.bin"
        path.write_bytes(self.key)
        simulator = Path(__file__).resolve().parents[1] / "sim" / "fake-pico.mjs"
        self.process = await asyncio.create_subprocess_exec(
            "node", str(simulator), "--key", str(path), "--port", "0",
            "--speed", "10", stdout=asyncio.subprocess.PIPE,
        )
        self.addAsyncCleanup(self.stop_sim)
        line = await asyncio.wait_for(self.process.stdout.readline(), 10)
        self.pico = TcpPico("127.0.0.1", int(line.rsplit(b":", 1)[1]))
        await self.pico.connect()
        self.addAsyncCleanup(self.pico.disconnect)

    async def stop_sim(self) -> None:
        if self.process.returncode is None:
            self.process.terminate()
        await self.process.wait()

    async def frame(self) -> bytes:
        nonce = await self.pico.read("challenge")
        return proto.sign(nonce, self.key, proto.OPS["stop"])

    async def denied(self, frame: bytes) -> None:
        with self.assertRaisesRegex(RuntimeError, "write not permitted"):
            await self.pico.write_control(frame)

    async def test_read_and_single_use(self) -> None:
        await self.denied(bytes(18))
        first = await self.frame()
        second = await self.frame()
        self.assertNotEqual(first, second)
        await self.pico.read("status")
        await self.pico.read("calibration")
        await self.denied(second[:-1])
        await self.pico.write_control(second)
        await self.denied(second)

    async def test_superseded_and_consumed(self) -> None:
        first = await self.frame()
        second = await self.frame()
        await self.denied(first)
        await self.denied(second)
        await self.pico.write_control(await self.frame())

    async def test_deadline_uses_real_time(self) -> None:
        frame = await self.frame()
        await asyncio.sleep(0.35)
        await self.pico.write_control(frame)
        frame = await self.frame()
        await asyncio.sleep(1.55)
        await self.denied(frame)

    async def test_disconnect(self) -> None:
        frame = await self.frame()
        await self.pico.disconnect()
        await asyncio.sleep(0.1)
        await self.pico.connect()
        await self.denied(frame)
        await self.pico.write_control(await self.frame())

    async def test_only_ranging_and_stop(self) -> None:
        from cleaner_gateway import Gateway
        gateway = Gateway(self.pico, self.key, ("127.0.0.1", 8770))
        self.assertTrue(await check_ranges(gateway))
        stats = (await self.pico.sim("stats"))["stats"]
        self.assertEqual(stats["executed"], {"1": 1, "6": 1})

    async def test_stop_on_read_error(self) -> None:
        gateway = AsyncMock()
        gateway.read_status.side_effect = [
            TimeoutError(), {"active": False, "busy": False, "stop_ack": True},
        ]
        gateway.execute.return_value = (True, "accepted")
        with self.assertRaises(TimeoutError):
            await check_ranges(gateway)
        gateway.execute.assert_awaited_once_with("stop", 1)


if __name__ == "__main__":
    unittest.main()
