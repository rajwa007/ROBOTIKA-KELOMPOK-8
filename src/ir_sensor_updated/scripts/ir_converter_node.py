#!/usr/bin/env python3
"""Konversi tiga topik Gazebo LaserScan menjadi keluaran digital IR ROS 2.

Catatan: LaserScan mengukur jarak, bukan warna/reflectance permukaan.
Ambang jarak hanya cocok jika simulasi memang membuat perbedaan jarak yang
mewakili garis. Untuk garis hitam/putih pada bidang datar diperlukan sensor
reflectance/plugin khusus atau kamera.
"""

import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Int32, Float32


class IRConverterNode(Node):
    def __init__(self):
        super().__init__('ir_converter_node')

        self.declare_parameter('threshold', 0.03)
        self.declare_parameter('near_value', 1)
        self.declare_parameter('far_value', 0)
        self.threshold = float(self.get_parameter('threshold').value)
        self.near_value = int(self.get_parameter('near_value').value)
        self.far_value = int(self.get_parameter('far_value').value)

        self.sensors = ('left', 'center', 'right')
        self.subscriptions = []
        self.digital_publishers = {}
        self.distance_publishers = {}

        for name in self.sensors:
            self.digital_publishers[name] = self.create_publisher(
                Int32, f'/ir_{name}', 10)
            self.distance_publishers[name] = self.create_publisher(
                Float32, f'/ir_{name}_distance', 10)
            self.subscriptions.append(
                self.create_subscription(
                    LaserScan,
                    f'/scan_{name}',
                    lambda msg, sensor=name: self.scan_callback(msg, sensor),
                    10,
                )
            )

        self.get_logger().info(
            'IR converter aktif: /scan_left, /scan_center, /scan_right '
            '-> /ir_left, /ir_center, /ir_right')
        self.get_logger().warning(
            'LaserScan hanya mengukur jarak, bukan membedakan warna hitam/putih. '
            'Kalibrasikan threshold dan validasi metode deteksi garis.')

    def scan_callback(self, msg: LaserScan, sensor: str):
        valid_ranges = [
            value for value in msg.ranges
            if math.isfinite(value)
            and value >= msg.range_min
            and (msg.range_max <= 0.0 or value <= msg.range_max)
        ]

        if not valid_ranges:
            self.get_logger().debug(f'Tidak ada range valid dari {sensor}')
            return

        # Satu sampel digunakan pada konfigurasi sensor ini. Jika lebih dari
        # satu, gunakan nilai minimum yang valid.
        distance = min(valid_ranges)

        distance_msg = Float32()
        distance_msg.data = float(distance)
        self.distance_publishers[sensor].publish(distance_msg)

        digital_msg = Int32()
        digital_msg.data = (
            self.near_value if distance <= self.threshold else self.far_value
        )
        self.digital_publishers[sensor].publish(digital_msg)


def main(args=None):
    rclpy.init(args=args)
    node = IRConverterNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
