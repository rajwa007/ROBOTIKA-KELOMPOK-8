"""Node controller line follower: /ir_left, /ir_center, /ir_right -> /cmd_vel.

Asumsi interface sementara (sepakati dengan orang 3):
  /ir_left, /ir_center, /ir_right bertipe std_msgs/Int32, 1 = sensor melihat garis, 0 = tidak.
"""
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Int32

from line_follower.pid_core import PID, line_error


class LineFollowerController(Node):
    def __init__(self):
        super().__init__('line_follower_controller')
        defaults = {
            'kp': 1.5, 'ki': 0.0, 'kd': 0.2,
            'base_speed': 0.15,      # m/s saat garis lurus
            'min_speed': 0.05,       # m/s saat belokan tajam
            'slowdown': 0.6,         # seberapa besar kecepatan turun saat |error| besar (0..1)
            'max_angular': 1.5,      # rad/s
            'search_angular': 0.8,   # rad/s saat garis hilang sesaat
            'lost_timeout': 1.5,     # detik sebelum robot berhenti
            'rate': 20.0,            # Hz
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        p = self.get_parameter

        self.pid = PID(p('kp').value, p('ki').value, p('kd').value,
                       output_limit=p('max_angular').value)
        self.ir = {'left': False, 'center': False, 'right': False}
        for side in self.ir:
            self.create_subscription(
                Int32, f'/ir_{side}',
                lambda msg, s=side: self.ir.__setitem__(s, bool(msg.data)), 10)

        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.last_error = 0.0
        self.last_seen = self.get_clock().now()
        self.last_time = self.get_clock().now()
        self.lost_warned = False
        self.create_timer(1.0 / p('rate').value, self.step)

    def step(self):
        now = self.get_clock().now()
        dt = (now - self.last_time).nanoseconds * 1e-9
        self.last_time = now
        p = self.get_parameter
        cmd = Twist()

        err = line_error(self.ir['left'], self.ir['center'], self.ir['right'])
        if err is not None:
            self.last_seen, self.last_error, self.lost_warned = now, err, False
            # error > 0 = garis di kanan -> belok kanan = angular.z negatif
            cmd.angular.z = -self.pid.compute(err, dt)
            cmd.linear.x = max(p('min_speed').value,
                               p('base_speed').value * (1.0 - p('slowdown').value * abs(err)))
        else:
            self.pid.reset()
            lost = (now - self.last_seen).nanoseconds * 1e-9
            if lost < p('lost_timeout').value:
                # putar ke arah terakhir garis terlihat
                direction = -1.0 if self.last_error > 0 else 1.0
                cmd.angular.z = direction * p('search_angular').value
            elif not self.lost_warned:
                self.get_logger().warn('Garis hilang, robot berhenti.')
                self.lost_warned = True
        self.pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = LineFollowerController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
