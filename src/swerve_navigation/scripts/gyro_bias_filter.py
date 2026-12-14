#!/usr/bin/env python3
"""Removes the gyro bias of the lidar IMU before it goes to the EKF.

A MEMS gyro reads a small rate even at rest (bias). Integrated by the EKF it
turns into heading drift. While the wheels say the robot is still, this node
averages the gyro reading as the bias; it publishes the IMU with the bias
subtracted. Nothing is published until the first estimate (robot standing
still for `calibration_time` after start).

in:  imu (sensor_msgs/Imu, raw), odom (nav_msgs/Odometry, wheel odometry)
out: imu_corrected (sensor_msgs/Imu)
"""
import math

import rclpy
import rclpy.executors
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu


class GyroBiasFilter(Node):
    def __init__(self):
        super().__init__("gyro_bias_filter")
        self.still_speed = self.declare_parameter("still_speed", 0.005).value   # m/s
        self.still_rate = self.declare_parameter("still_rate", 0.005).value     # rad/s
        self.settle_time = self.declare_parameter("settle_time", 0.5).value     # s still before use
        self.calibration_time = self.declare_parameter("calibration_time", 2.0).value  # s
        self.time_constant = self.declare_parameter("time_constant", 10.0).value  # s, later updates
        # Later updates skip samples this far from the current bias (rad/s): the
        # chassis can turn while the wheels report standstill (e.g. wheels
        # steering in place), and that rotation was averaged in as bias (trek3
        # mapping: 0.9 deg/min heading drift; gyro noise is 0.002 rad/s).
        self.max_update = self.declare_parameter("max_update", 0.01).value

        self.bias = [0.0, 0.0, 0.0]
        self.calibrated = False
        self.samples = 0
        self.sum = [0.0, 0.0, 0.0]
        self.still_since = None
        self.last_imu_time = None

        self.pub = self.create_publisher(Imu, "imu_corrected", 50)
        self.create_subscription(Odometry, "odom", self.on_odom, 20)
        self.create_subscription(Imu, "imu", self.on_imu, 100)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_odom(self, msg):
        v = msg.twist.twist
        still = (math.hypot(v.linear.x, v.linear.y) < self.still_speed
                 and abs(v.angular.z) < self.still_rate)
        if not still:
            self.still_since = None
        elif self.still_since is None:
            self.still_since = self.now()

    def is_still(self):
        return self.still_since is not None and self.now() - self.still_since > self.settle_time

    def on_imu(self, msg):
        w = msg.angular_velocity
        sample = [w.x, w.y, w.z]
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        dt = 0.0 if self.last_imu_time is None else max(0.0, t - self.last_imu_time)
        self.last_imu_time = t

        if self.is_still():
            if not self.calibrated:
                self.samples += 1
                self.sum = [s + x for s, x in zip(self.sum, sample)]
                if self.now() - self.still_since > self.settle_time + self.calibration_time:
                    self.bias = [s / self.samples for s in self.sum]
                    self.calibrated = True
                    self.get_logger().info(
                        "gyro bias [%.4f %.4f %.4f] rad/s from %d samples"
                        % (*self.bias, self.samples))
            elif all(abs(x - b) < self.max_update for b, x in zip(self.bias, sample)):
                a = min(1.0, dt / self.time_constant)
                self.bias = [b + a * (x - b) for b, x in zip(self.bias, sample)]
        elif not self.calibrated:
            # Moved before the first estimate: start again.
            self.samples = 0
            self.sum = [0.0, 0.0, 0.0]

        if not self.calibrated:
            return
        out = msg
        out.angular_velocity.x -= self.bias[0]
        out.angular_velocity.y -= self.bias[1]
        out.angular_velocity.z -= self.bias[2]
        self.pub.publish(out)


def main():
    rclpy.init()
    node = GyroBiasFilter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
