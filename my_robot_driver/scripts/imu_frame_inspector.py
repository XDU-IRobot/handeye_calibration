#!/usr/bin/env python3
"""Utility to inspect raw IMU orientation frames from the gimbal serial link.

This script mimics the parsing logic used by `robot_tf_publisher.py`, but instead
of publishing TFs it prints every decoded quaternion along with change
statistics. Use it to verify that the hardware is actually streaming varying
attitude data.
"""

from __future__ import annotations

import argparse
import math
import struct
import sys
import time
from collections import deque
from dataclasses import dataclass
from typing import Deque, Optional, Tuple

import serial


@dataclass
class Frame:
    timestamp: int
    quaternion: Tuple[float, float, float, float]
    robot_id: int
    mode: int
    raw_bytes: bytes

    def orientation_diff(self, other: "Frame") -> float:
        """Return angular difference (in degrees) between two quaternions."""
        q1 = self.quaternion
        q2 = other.quaternion
        dot = q1[0] * q2[0] + q1[1] * q2[1] + q1[2] * q2[2] + q1[3] * q2[3]
        dot = max(min(dot, 1.0), -1.0)
        return math.degrees(2.0 * math.acos(abs(dot)))


class SerialFrameReader:
    def __init__(
        self,
        port: str,
        baud: int,
        timeout: float,
        sof_marker: int,
        eof_marker: int,
        frame_size: int = 25,
    ) -> None:
        self.serial = serial.Serial(port, baudrate=baud, timeout=timeout)
        self.sof_marker = sof_marker
        self.eof_marker = eof_marker
        self.frame_size = frame_size
        self.buffer = bytearray()

    # ------------------------------------------------------------------
    def read_frame(self) -> Optional[Frame]:
        if self.serial.in_waiting:
            self.buffer.extend(self.serial.read(self.serial.in_waiting))

        while len(self.buffer) >= self.frame_size:
            if self.buffer[0] != self.sof_marker:
                self.buffer.pop(0)
                continue

            chunk = self.buffer[: self.frame_size]
            if chunk[-1] != self.eof_marker:
                # malformed packet -> drop SOF, continue searching
                self.buffer.pop(0)
                continue

            try:
                frame = self._decode(chunk)
            except Exception as exc:  # pragma: no cover - diagnostic
                print(f"[WARN] Failed to decode frame: {exc}")
                self.buffer.pop(0)
                continue

            del self.buffer[: self.frame_size]
            return frame

        return None

    # ------------------------------------------------------------------
    def _decode(self, chunk: bytes) -> Frame:
        timestamp = struct.unpack('<I', chunk[2:6])[0]
        q0 = struct.unpack('<f', chunk[6:10])[0]
        q1 = struct.unpack('<f', chunk[10:14])[0]
        q2 = struct.unpack('<f', chunk[14:18])[0]
        q3 = struct.unpack('<f', chunk[18:22])[0]
        robot_id = chunk[22]
        mode = chunk[23]
        return Frame(
            timestamp=timestamp,
            quaternion=(q0, q1, q2, q3),
            robot_id=robot_id,
            mode=mode,
            raw_bytes=bytes(chunk),
        )


# ----------------------------------------------------------------------
def run_inspector(args: argparse.Namespace) -> None:
    reader = SerialFrameReader(
        port=args.port,
        baud=args.baud,
        timeout=args.timeout,
        sof_marker=args.sof,
        eof_marker=args.eof,
        frame_size=args.frame_size,
    )
    print(
        f"Listening on {args.port} @ {args.baud} baud – press Ctrl+C to stop."
    )

    history: Deque[Frame] = deque(maxlen=args.history)
    last_print: Optional[Frame] = None

    try:
        while True:
            frame = reader.read_frame()
            if frame is None:
                time.sleep(args.poll_interval)
                continue

            history.append(frame)
            diff_str = "n/a"
            if last_print is not None:
                diff = frame.orientation_diff(last_print)
                diff_str = f"{diff:.3f}°"

            quat = frame.quaternion
            print(
                "timestamp={:>10d} robot_id={} mode={} | q0={:+.6f} q1={:+.6f} q2={:+.6f} q3={:+.6f} | Δ={}".format(
                    frame.timestamp,
                    frame.robot_id,
                    frame.mode,
                    quat[0],
                    quat[1],
                    quat[2],
                    quat[3],
                    diff_str,
                )
            )
            last_print = frame

            if args.dump_raw:
                print(f"  raw: {frame.raw_bytes.hex()}")

            if args.summary and len(history) == history.maxlen:
                summarize(history)
                history.clear()

    except KeyboardInterrupt:
        print("\nStopping inspector.")
    finally:
        reader.serial.close()


def summarize(history: Deque[Frame]) -> None:
    diffs = [history[i].orientation_diff(history[i - 1]) for i in range(1, len(history))]
    if not diffs:
        return
    max_diff = max(diffs)
    mean_diff = sum(diffs) / len(diffs)
    print(
        "[SUMMARY] samples={}, max Δ={:.3f}°, mean Δ={:.3f}°".format(
            len(history), max_diff, mean_diff
        )
    )


# ----------------------------------------------------------------------
def parse_args(argv: Optional[list[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Inspect raw IMU quaternion frames.")
    parser.add_argument('--port', default='/dev/ttyACM0', help='Serial device path (default: /dev/ttyACM0)')
    parser.add_argument('--baud', type=int, default=115200, help='Serial baud rate (default: 115200)')
    parser.add_argument('--timeout', type=float, default=0.1, help='Serial read timeout in seconds')
    parser.add_argument('--poll-interval', type=float, default=0.01, help='Sleep between read attempts (seconds)')
    parser.add_argument('--sof', type=lambda x: int(x, 0), default='0x55', help='SOF marker byte (e.g. 0x55)')
    parser.add_argument('--eof', type=lambda x: int(x, 0), default='0xff', help='EOF marker byte (e.g. 0xff)')
    parser.add_argument('--frame-size', type=int, default=25, help='Expected frame size in bytes (default: 25)')
    parser.add_argument('--history', type=int, default=50, help='Frame window size for summary statistics')
    parser.add_argument('--summary', action='store_true', help='Print summary statistics every <history> frames')
    parser.add_argument('--dump-raw', action='store_true', help='Also print raw frame bytes in hex')
    return parser.parse_args(argv)


def main(argv: Optional[list[str]] = None) -> None:
    args = parse_args(argv)
    run_inspector(args)


if __name__ == '__main__':
    main(sys.argv[1:])
