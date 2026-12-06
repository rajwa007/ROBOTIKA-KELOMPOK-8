#!/usr/bin/env python3
"""Convert three Gazebo Fortress Ray/LaserScan sensors to digital IR signals.

Contract with the line-follower controller:
  /ir_left, /ir_center, /ir_right : std_msgs/Int32
  1 = sensor sees the black line
  0 = sensor sees the white/background surface

IMPORTANT:
This node classifies LaserScan.intensities (laser retro-reflectivity), not
LaserScan.ranges. The track world must assign different <laser_retro> values
to the collision surfaces of the black line and the background.
"""

import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32, Int32

from ir_logic import classify_black


class IRConverterNode(Node):
    def __init__(self):
        super().__init__('ir_converter_node')

        self.declare_parameter('black_intensity_threshold', 0.25)
        self.declare_parameter('publish_distance_debug', True)
        self.threshold = float(
            self.get_parameter('black_intensity_threshold').value
        )
        self.publish_distance_debug = bool(
            self.get_parameter('publish_distance_debug').value
        )
        if not math.isfinite(self.threshold):
            raise ValueError('black_intensity_threshold harus angka finite')

        self.sensors = ('left', 'center', 'right')
        self.subscriptions = []
        self.digital_publishers = {}
        self.intensity_publishers = {}
        self.distance_publishers = {}
        self.missing_intensity_warned = {name: False for name in self.sensors}

        for name in self.sensors:
            self.digital_publishers[name] = self.create_publisher(
                Int32, f'/ir_{name}', 10
            )
            self.intensity_publishers[name] = self.create_publisher(
                Float32, f'/ir_{name}_intensity', 10
            )
            if self.publish_distance_debug:
                self.distance_publishers[name] = self.create_publisher(
                    Float32, f'/ir_{name}_distance', 10
                )
            self.subscriptions.append(
                self.create_subscription(
                    LaserScan,
                    f'/scan_{name}',
                    lambda msg, sensor=name: self.scan_callback(msg, sensor),
                    10,
                )
            )

        self.get_logger().info(
            'IR converter aktif: intensitas rendah (marka hitam) -> 1; '
            'intensitas tinggi (latar putih) -> 0. '
            f'Threshold={self.threshold:.3f}'
        )
        self.get_logger().warn(
            'Pastikan collision marka hitam dan lantai putih memiliki nilai '
            '<laser_retro> yang berbeda di world SDF.'
        )

    def scan_callback(self, msg: LaserScan, sensor: str):
        # Jarak hanya diterbitkan untuk debugging; tidak dipakai menentukan hitam/putih.
        if self.publish_distance_debug:
            valid_ranges = [
                float(v) for v in msg.ranges
                if math.isfinite(float(v))
                and float(v) >= msg.range_min
                and (msg.range_max <= 0.0 or float(v) <= msg.range_max)
            ]
            if valid_ranges:
                distance_msg = Float32()
                distance_msg.data = min(valid_ranges)
                self.distance_publishers[sensor].publish(distance_msg)

        result = classify_black(msg.intensities, self.threshold)
        if result is None:
            # Fail-safe: do not claim a black line when reflectivity data is absent.
            digital_msg = Int32()
            digital_msg.data = 0
            self.digital_publishers[sensor].publish(digital_msg)
            if not self.missing_intensity_warned[sensor]:
                self.get_logger().error(
                    f'/scan_{sensor} tidak memiliki data intensities yang valid. '
                    'Periksa <laser_retro> pada collision track dan keluaran sensor.'
                )
                self.missing_intensity_warned[sensor] = True
            return

        digital_value, intensity = result
        self.missing_intensity_warned[sensor] = False

        intensity_msg = Float32()
        intensity_msg.data = float(intensity)
        self.intensity_publishers[sensor].publish(intensity_msg)

        digital_msg = Int32()
        digital_msg.data = int(digital_value)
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
