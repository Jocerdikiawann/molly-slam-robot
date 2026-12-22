#!/usr/bin/env python3

import math
import time
from collections import deque

import rclpy

from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist


WHEEL_RADIUS = 0.03
WHEEL_BASE = 0.20


class MollyMonitor(Node):

    def __init__(self):
        super().__init__('molly_monitor')

        self.samples = deque()

        self.cmd_linear = 0.0
        self.cmd_angular = 0.0

        self.last_command = None
        self.last_odom = None

        self.create_subscription(
            Odometry,
            '/odom',
            self.odom_callback,
            20
        )

        self.create_subscription(
            Twist,
            '/cmd_vel',
            self.command_callback,
            10
        )

        self.create_timer(0.5, self.display)

    def command_callback(self, msg):
        self.cmd_linear = msg.linear.x
        self.cmd_angular = msg.angular.z

        self.last_command = time.monotonic()

    def odom_callback(self, msg):
        now = time.monotonic()

        linear = msg.twist.twist.linear.x
        angular = msg.twist.twist.angular.z

        self.samples.append((now, linear, angular))

        self.last_odom = now

    def display(self):
        now = time.monotonic()

        while self.samples and now - self.samples[0][0] > 1.0:
            self.samples.popleft()

        if not self.samples:
            print("Waiting for odometry...")
            return

        count = len(self.samples)

        linear = sum(
            sample[1] for sample in self.samples
        ) / count

        angular = sum(
            sample[2] for sample in self.samples
        ) / count

        v_left = linear - angular * WHEEL_BASE / 2.0
        v_right = linear + angular * WHEEL_BASE / 2.0

        rpm_left = (
            v_left * 60.0 / (2.0 * math.pi * WHEEL_RADIUS)
        )

        rpm_right = (
            v_right * 60.0 / (2.0 * math.pi * WHEEL_RADIUS)
        )

        command_age = (
            (now - self.last_command) * 1000
            if self.last_command is not None
            else float('inf')
        )

        odom_age = (now - self.last_odom) * 1000

        print(
            f"CMD [{self.cmd_linear:+.3f}, "
            f"{self.cmd_angular:+.3f}] | "
            f"ODOM [{linear:+.3f}, {angular:+.3f}] | "
            f"RPM L/R [{rpm_left:+.2f}, "
            f"{rpm_right:+.2f}] | "
            f"CMD age {command_age:.0f}ms | "
            f"ODOM age {odom_age:.0f}ms"
        )


def main():
    rclpy.init()

    node = MollyMonitor()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
