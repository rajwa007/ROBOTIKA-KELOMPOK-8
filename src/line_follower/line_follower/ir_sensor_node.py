#!/usr/bin/env python3
"""
Node konverter 3 sensor optik/IR (kiri, tengah, kanan) dari Gazebo Image
dengan profil QoS SensorData dan kalibrasi ambang gelap-terang otomatis.
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Int32, Float32


class IRSensorSimNode(Node):
    def __init__(self):
        super().__init__('ir_sensor_node')
        self.declare_parameter('threshold', 50.0)
        self.fallback_threshold = float(self.get_parameter('threshold').value)

        self.sensors = ('left', 'center', 'right')
        self.digital_pubs = {}
        self.brightness_pubs = {}
        self.latest_brightness = {'left': None, 'center': None, 'right': None}
        self.latest_digital = {'left': 0, 'center': 0, 'right': 0}

        self.min_seen = 255.0
        self.max_seen = 0.0

        for name in self.sensors:
            self.digital_pubs[name] = self.create_publisher(Int32, f'/ir_{name}', 10)
            self.brightness_pubs[name] = self.create_publisher(
                Float32, f'/ir_{name}_brightness', 10
            )
            self.create_subscription(
                Image,
                f'/ir_{name}/image_raw',
                lambda msg, s=name: self.image_callback(msg, s),
                qos_profile_sensor_data,
            )

        self.create_timer(2.0, self.log_status)
        self.get_logger().info('Sensor IR optik aktif (QoS SensorData + kalibrasi otomatis)')

    def image_callback(self, msg: Image, sensor: str):
        if not msg.data:
            return

        avg_brightness = sum(msg.data) / len(msg.data)
        self.latest_brightness[sensor] = avg_brightness

        if avg_brightness < self.min_seen:
            self.min_seen = avg_brightness
        if avg_brightness > self.max_seen:
            self.max_seen = avg_brightness

        if (self.max_seen - self.min_seen) > 25.0:
            active_threshold = 0.5 * (self.min_seen + self.max_seen)
        else:
            active_threshold = self.fallback_threshold

        b_msg = Float32()
        b_msg.data = float(avg_brightness)
        self.brightness_pubs[sensor].publish(b_msg)

        is_black = 1 if avg_brightness < active_threshold else 0
        self.latest_digital[sensor] = is_black

        d_msg = Int32()
        d_msg.data = is_black
        self.digital_pubs[sensor].publish(d_msg)

    def log_status(self):
        if self.latest_brightness['center'] is None:
            self.get_logger().warn('Menunggu data gambar dari /ir_*/image_raw...')
        else:
            self.get_logger().info(
                f"IR Digital [L,C,R]: [{self.latest_digital['left']}, "
                f"{self.latest_digital['center']}, {self.latest_digital['right']}] | "
                f"Cahaya: L={self.latest_brightness['left']:.1f}, "
                f"C={self.latest_brightness['center']:.1f}, "
                f"R={self.latest_brightness['right']:.1f}"
            )


def main(args=None):
    rclpy.init(args=args)
    node = IRSensorSimNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
