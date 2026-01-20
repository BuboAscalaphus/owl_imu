#!/usr/bin/env python3
from collections import deque
from dataclasses import dataclass
from math import sqrt
from typing import Deque, List, Tuple, Optional

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import Imu
from owl_msgs.msg import BoolStamped


def _norm3(x: float, y: float, z: float) -> float:
    return sqrt(x * x + y * y + z * z)


def _mean_std(values: List[float]) -> Tuple[float, float]:
    n = len(values)
    if n == 0:
        return 0.0, 0.0
    m = sum(values) / n
    var = 0.0
    for v in values:
        d = v - m
        var += d * d
    var /= n
    return m, sqrt(var)


@dataclass
class ImuSample:
    sec: int
    nsec: int
    ax: float
    ay: float
    az: float
    gx: float
    gy: float
    gz: float


class ImuStationaryPublisher(Node):
    def __init__(self):
        super().__init__("imu_stationary_publisher")

        # --- IO params
        self.declare_parameter("imu_topic", "/imu/data_raw")
        self.declare_parameter("stationary_topic", "/imu/is_stationary")
        self.declare_parameter("frame_id", "imu")
        self.declare_parameter("imu_qos_depth", 50)

        # --- processing params
        self.declare_parameter("buffer_size", 1000)
        self.declare_parameter("stationary_window_size", 100)
        self.declare_parameter("publish_hz", 20.0)

        self.declare_parameter("accel_std_thresh", 0.08)  # m/s^2 (tune)
        self.declare_parameter("gyro_mean_thresh", 0.03)  # rad/s (tune)

        # Load
        self.imu_topic = str(self.get_parameter("imu_topic").value)
        self.stationary_topic = str(self.get_parameter("stationary_topic").value)
        self.frame_id = str(self.get_parameter("frame_id").value)
        self.imu_qos_depth = int(self.get_parameter("imu_qos_depth").value)

        self.buffer_size = max(10, int(self.get_parameter("buffer_size").value))
        self.stationary_window_size = max(5, int(self.get_parameter("stationary_window_size").value))
        if self.stationary_window_size > self.buffer_size:
            self.get_logger().warn("stationary_window_size > buffer_size, clamping")
            self.stationary_window_size = self.buffer_size

        self.publish_hz = float(self.get_parameter("publish_hz").value)
        if self.publish_hz <= 0.0:
            self.get_logger().warn("publish_hz must be > 0, forcing 10.0")
            self.publish_hz = 10.0

        self.accel_std_thresh = float(self.get_parameter("accel_std_thresh").value)
        self.gyro_mean_thresh = float(self.get_parameter("gyro_mean_thresh").value)

        # Buffer
        self.buf: Deque[ImuSample] = deque(maxlen=self.buffer_size)

        # Pub/Sub
        self.pub = self.create_publisher(BoolStamped, self.stationary_topic, 10)
        self.sub = self.create_subscription(Imu, self.imu_topic, self._on_imu, self.imu_qos_depth)

        # Timer
        self.timer = self.create_timer(1.0 / self.publish_hz, self._tick)

        self.get_logger().info(
            "ImuStationaryPublisher started\n"
            f"  imu_topic={self.imu_topic}\n"
            f"  stationary_topic={self.stationary_topic}\n"
            f"  publish_hz={self.publish_hz}\n"
            f"  buffer_size={self.buffer_size}, stationary_window_size={self.stationary_window_size}\n"
            f"  accel_std_thresh={self.accel_std_thresh}, gyro_mean_thresh={self.gyro_mean_thresh}\n"
        )

    def _on_imu(self, msg: Imu):
        a = msg.linear_acceleration
        g = msg.angular_velocity
        self.buf.append(ImuSample(
            sec=int(msg.header.stamp.sec),
            nsec=int(msg.header.stamp.nanosec),
            ax=float(a.x), ay=float(a.y), az=float(a.z),
            gx=float(g.x), gy=float(g.y), gz=float(g.z),
        ))

    def _tick(self):
        if len(self.buf) < self.stationary_window_size:
            return

        window = list(self.buf)[-self.stationary_window_size:]
        last = window[-1]

        accel_norms = [_norm3(s.ax, s.ay, s.az) for s in window]
        gyro_norms = [_norm3(s.gx, s.gy, s.gz) for s in window]

        _, accel_std = _mean_std(accel_norms)
        gyro_mean, _ = _mean_std(gyro_norms)

        stationary = (accel_std < self.accel_std_thresh) and (gyro_mean < self.gyro_mean_thresh)

        out = BoolStamped()
        out.header.stamp.sec = last.sec
        out.header.stamp.nanosec = last.nsec
        out.header.frame_id = self.frame_id
        out.data = bool(stationary)

        self.pub.publish(out)


def main():
    rclpy.init()
    node = ImuStationaryPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
