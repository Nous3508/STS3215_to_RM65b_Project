#!/usr/bin/env python3
"""
serial_sts_jointstate_node.py

Read STS3215 joint angles from UART lines like:
A,@11,-117,@12,4,@13,-6,@14,-82,@15,16,@16,84

Assumptions (based on your info):
- Values are angles in degrees.
- One line may contain all joints; we publish when we have a full set.
- Servo IDs order is given by --ids (default: 11,12,13,14,15,16)
- Output topic: /hand_arm/joint_states with names hand_joint1..hand_joint6
"""

from __future__ import annotations

import argparse
import math
import time
from dataclasses import dataclass
from typing import Dict, List, Optional, Tuple

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

import serial
from serial import SerialException


def parse_frame(line: str) -> Dict[int, float]:
    """
    Parse a single line.

    Expected tokens: A,@11,-117,@12,4,...
    Returns: {11: -117.0, 12: 4.0, ...}
    """
    line = line.strip()
    if not line:
        return {}

    toks = [t.strip() for t in line.split(",") if t.strip() != ""]
    if not toks:
        return {}

    # Must start with 'A' (you can relax this if needed)
    if not toks[0].upper().startswith("A"):
        return {}

    out: Dict[int, float] = {}
    i = 1
    while i + 1 < len(toks):
        idtok = toks[i]
        valtok = toks[i + 1]
        i += 2

        if not idtok.startswith("@"):
            continue
        try:
            sid = int(idtok[1:])
            val = float(valtok)
        except Exception:
            continue

        out[sid] = val

    return out


@dataclass
class SerialConfig:
    port: str
    baud: int
    timeout_s: float
    reconnect_s: float


class SerialSTSJointStateNode(Node):
    def __init__(
        self,
        serial_cfg: SerialConfig,
        ids: List[int],
        publish_topic: str,
        frame_prefix: str,
        publish_rate_hz: float,
        expect_full_frame: bool,
    ):
        super().__init__("serial_sts_jointstate_node")

        self.serial_cfg = serial_cfg
        self.ids = ids
        self.expect_full_frame = expect_full_frame

        self.pub = self.create_publisher(JointState, publish_topic, 10)
        self.joint_names = [f"{frame_prefix}{i+1}" for i in range(len(ids))]

        self.ser: Optional[serial.Serial] = None
        self.last_values_deg: Dict[int, float] = {}
        self.last_publish_time = 0.0
        self.publish_period = 1.0 / publish_rate_hz if publish_rate_hz > 0 else 0.0

        self.timer = self.create_timer(0.005, self._tick)  # 200 Hz internal loop

        self.get_logger().info(
            f"Starting. port={serial_cfg.port} baud={serial_cfg.baud} ids={ids} "
            f"publish_topic={publish_topic} publish_rate_hz={publish_rate_hz}"
        )

    def _open_serial(self) -> bool:
        try:
            self.ser = serial.Serial(
                self.serial_cfg.port,
                self.serial_cfg.baud,
                timeout=self.serial_cfg.timeout_s,
            )
            # flush stale bytes
            try:
                self.ser.reset_input_buffer()
            except Exception:
                pass
            self.get_logger().info(f"Serial opened: {self.serial_cfg.port}")
            return True
        except PermissionError as e:
            self.get_logger().error(
                f"Permission denied opening {self.serial_cfg.port}. "
                f"Fix: add user to dialout and re-login, or run `newgrp dialout`. Details: {e}"
            )
        except SerialException as e:
            self.get_logger().error(
                f"Failed to open serial port {self.serial_cfg.port}: {e}"
            )
        except Exception as e:
            self.get_logger().error(f"Unexpected error opening serial: {e}")
        self.ser = None
        return False

    def _close_serial(self) -> None:
        if self.ser is not None:
            try:
                self.ser.close()
            except Exception:
                pass
        self.ser = None

    def _maybe_publish(self) -> None:
        now = time.time()
        if self.publish_period > 0 and (now - self.last_publish_time) < self.publish_period:
            return

        if self.expect_full_frame:
            if any(sid not in self.last_values_deg for sid in self.ids):
                return

        positions_rad: List[float] = []
        for sid in self.ids:
            deg = self.last_values_deg.get(sid, 0.0)
            positions_rad.append(math.radians(deg))

        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.joint_names
        msg.position = positions_rad
        self.pub.publish(msg)

        self.last_publish_time = now

    def _readline(self) -> Optional[str]:
        assert self.ser is not None
        raw = self.ser.readline()
        if not raw:
            return None
        try:
            return raw.decode("utf-8", errors="ignore").strip()
        except Exception:
            return None

    def _tick(self) -> None:
        # Ensure serial is open
        if self.ser is None:
            if not self._open_serial():
                time.sleep(self.serial_cfg.reconnect_s)
                return

        # Read and parse
        try:
            line = self._readline()
        except Exception as e:
            self.get_logger().warn(f"Serial read error: {e}. Will reconnect.")
            self._close_serial()
            time.sleep(self.serial_cfg.reconnect_s)
            return

        if not line:
            return

        data = parse_frame(line)
        if not data:
            return

        # update last values
        updated = False
        for sid, val in data.items():
            if sid in self.ids:
                self.last_values_deg[sid] = val
                updated = True

        if updated:
            self._maybe_publish()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--port",
        default="/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0",
        help="Serial device path. Prefer /dev/serial/by-id/...",
    )
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--ids", default="11,12,13,14,15,16")
    parser.add_argument("--topic", default="/hand_arm/joint_states")
    parser.add_argument("--name-prefix", default="hand_joint")
    parser.add_argument("--timeout", type=float, default=0.2)
    parser.add_argument("--reconnect", type=float, default=1.0)
    parser.add_argument(
        "--publish-rate",
        type=float,
        default=60.0,
        help="Max publish rate (Hz). 0 means publish every time a full frame arrives.",
    )
    parser.add_argument(
        "--partial",
        action="store_true",
        help="Publish even if not all joints have been seen yet (missing joints -> 0).",
    )
    args = parser.parse_args()

    ids = [int(x.strip()) for x in args.ids.split(",") if x.strip()]

    rclpy.init()
    node = SerialSTSJointStateNode(
        serial_cfg=SerialConfig(
            port=args.port,
            baud=args.baud,
            timeout_s=args.timeout,
            reconnect_s=args.reconnect,
        ),
        ids=ids,
        publish_topic=args.topic,
        frame_prefix=args.name_prefix,
        publish_rate_hz=args.publish_rate,
        expect_full_frame=(not args.partial),
    )
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._close_serial()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()