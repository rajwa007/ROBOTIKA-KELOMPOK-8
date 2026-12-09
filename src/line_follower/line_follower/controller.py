import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Int32

from line_follower.pid_core import PID, line_error


class LineFollowerController(Node):

    def __init__(self):
        super().__init__('line_follower_controller')

        self.declare_parameter('kp', 1.65)
        self.declare_parameter('ki', 0.0)
        self.declare_parameter('kd', 0.65)

        self.declare_parameter('base_speed', 0.17)
        self.declare_parameter('min_speed', 0.05)
        self.declare_parameter('max_angular', 2.4)

        # Merayap pelan sambil berputar saat menemui tikungan tajam 90 derajat
        self.declare_parameter('search_speed', 0.0333)
        self.declare_parameter('search_angular', 1.55)
        self.declare_parameter('lost_timeout', 6.0)

        self.declare_parameter('rate', 40.0)
        p = self.get_parameter

        self.pid = PID(
            p('kp').value,
            p('ki').value,
            p('kd').value,
            output_limit=p('max_angular').value
        )

        self.ir = {'left': False, 'center': False, 'right': False}
        self.sensor_ready = {'left': False, 'center': False, 'right': False}

        for side in self.ir:
            self.create_subscription(
                Int32,
                f'/ir_{side}',
                lambda msg, s=side: self.sensor_callback(msg, s),
                10
            )

        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.last_error = 0.0
        self.last_direction = 0
        self.last_seen = None
        self.last_time = None
        self.start_time = None

        self.all_black_since = None
        self.finished = False

        self.create_timer(1.0 / p('rate').value, self.control_loop)
        self.get_logger().info('Line follower controller aktif (anti-false-stop di tikungan).')

    def sensor_callback(self, msg, side):
        self.ir[side] = bool(msg.data)
        self.sensor_ready[side] = True

    def is_all_black(self):
        return self.ir['left'] and self.ir['center'] and self.ir['right']

    def follow_line(self, dt):
        p = self.get_parameter
        cmd = Twist()

        error = line_error(self.ir['left'], self.ir['center'], self.ir['right'])

        if error is not None:
            self.last_seen = self.get_clock().now()
            self.last_error = error

            if error < -0.1:
                self.last_direction = -1
            elif error > 0.1:
                self.last_direction = 1

            cmd.angular.z = -self.pid.compute(error, dt)
            cmd.linear.x = max(
                p('min_speed').value,
                p('base_speed').value * (1.0 - 0.80 * abs(error))
            )
            return cmd

        if self.last_seen is None:
            lost_time = 0.0
        else:
            lost_time = (self.get_clock().now() - self.last_seen).nanoseconds * 1e-9

        self.pid.reset()

        if lost_time < p('lost_timeout').value:
            cmd.linear.x = p('search_speed').value
            if self.last_direction < 0:
                cmd.angular.z = p('search_angular').value
            elif self.last_direction > 0:
                cmd.angular.z = -p('search_angular').value
            else:
                cmd.angular.z = p('search_angular').value
        else:
            cmd.linear.x = 0.0
            cmd.angular.z = 0.0

        return cmd

    def control_loop(self):
        if self.finished:
            self.pub.publish(Twist())
            return

        if not all(self.sensor_ready.values()):
            return

        now = self.get_clock().now()

        if self.last_time is None:
            self.last_time = now
            self.last_seen = now
            self.start_time = now
            return

        dt = (now - self.last_time).nanoseconds * 1e-9
        if dt <= 0.0:
            return

        self.last_time = now
        elapsed_total = (now - self.start_time).nanoseconds * 1e-9

        # Berhenti otomatis HANYA jika ketiga sensor berada di atas bidang hitam lebar (> 0.55 detik)
        if self.is_all_black() and elapsed_total > 6.0:
            if self.all_black_since is None:
                self.all_black_since = now
            elif (now - self.all_black_since).nanoseconds * 1e-9 >= 0.55:
                self.finished = True
                self.pub.publish(Twist())
                self.get_logger().info('FINISH tercapai! Robot berhenti tepat di tengah target bullseye.')
                return
        else:
            self.all_black_since = None

        self.pub.publish(self.follow_line(dt))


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
