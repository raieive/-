"""自動清潔 USB 終端，連線期間持續傳送心跳。"""

import argparse
import select
import sys
import time

import serial


def run(pico: serial.Serial) -> None:
    """每 100 ms 送心跳，同時轉送終端輸入及 Pico 回覆。"""
    next_heartbeat = time.monotonic()
    while True:
        now = time.monotonic()
        if now >= next_heartbeat:
            pico.write(b'heartbeat\n')
            next_heartbeat = now + 0.1
        readable, _, _ = select.select(
            [sys.stdin, pico], [], [], max(0.0, next_heartbeat - time.monotonic())
        )
        if pico in readable:
            reply = pico.read(max(1, pico.in_waiting))
            sys.stdout.buffer.write(reply)
            sys.stdout.buffer.flush()
        if sys.stdin in readable:
            command = sys.stdin.readline()
            if not command:
                return
            pico.write(command.strip().encode('ascii') + b'\n')


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('port', help='Pico W 的 USB 序列埠')
    args = parser.parse_args()
    try:
        with serial.Serial(args.port, 115200, timeout=0, write_timeout=0.2,
                           exclusive=True) as pico:
            time.sleep(1)
            pico.reset_input_buffer()
            try:
                run(pico)
            finally:
                pico.write(b'stop\n')
    except KeyboardInterrupt:
        return 0
    except (OSError, ValueError) as error:
        print(f'USB 終端中止：{error}', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
