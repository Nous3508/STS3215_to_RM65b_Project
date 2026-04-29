#!/usr/bin/env python3
from __future__ import annotations

import argparse
from typing import List

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


class HandToRMJointStates(Node):
    def __init__(self, in_topic: str, out_topic: str, rm_joint_names: List[str], signs: List[float], offsets: List[float]):
        super().__init__("hand_to_rm_jointstates_node")
        self.rm_joint_names = rm_joint_names
        self.signs = signs
        self.offsets = offsets

        if len(self.signs) != len(self.rm_joint_names):
            raise ValueError("signs length must equal rm_joint_names length")
        if len(self.offsets) != len(self.rm_joint_names):
            raise ValueError("offsets length must equal rm_joint_names length")

        self.sub = self.create_subscription(JointState, in_topic, self.cb, 10)
        self.pub = self.create_publisher(JointState, out_topic, 10)

        self.get_logger().info(
            f"Bridging {in_topic} -> {out_topic}, names={self.rm_joint_names}, signs={self.signs}, offsets={self.offsets}"
        )

    def cb(self, msg: JointState):
        n = len(self.rm_joint_names)
        if len(msg.position) < n:
            return

        out = JointState()
        out.header.stamp = self.get_clock().now().to_msg()
        out.name = self.rm_joint_names

        pos = list(msg.position[:n])
        # apply sign + offset: q_out = sign*q_in + offset
        out.position = [(self.signs[i] * pos[i] + self.offsets[i]) for i in range(n)]

        self.pub.publish(out)


def _parse_floats_csv(s: str) -> List[float]:
    return [float(x.strip()) for x in s.split(",") if x.strip()]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--in-topic", default="/hand_arm/joint_states")
    parser.add_argument("--out-topic", default="/joint_states")
    parser.add_argument("--rm-names", default="joint1,joint2,joint3,joint4,joint5,joint6")
    # Default: flip 1,4,6
    parser.add_argument("--signs", default="-1,1,1,-1,1,-1")
    parser.add_argument("--offsets", default="0,0,0,0,0,0")
    args = parser.parse_args()

    rm_joint_names = [x.strip() for x in args.rm_names.split(",") if x.strip()]
    signs = _parse_floats_csv(args.signs)
    offsets = _parse_floats_csv(args.offsets)

    rclpy.init()
    node = HandToRMJointStates(args.in_topic, args.out_topic, rm_joint_names, signs, offsets)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()