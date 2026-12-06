"""
Node controller line follower:

/ir_left
/ir_center
/ir_right

        ↓

PID line following

        ↓

/cmd_vel
"""

import rclpy

from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Int32

from line_follower.pid_core import PID, line_error


class LineFollowerController(Node):

    def __init__(self):

        super().__init__(
            'line_follower_controller'
        )

        defaults = {
            'kp': 1.5,
            'ki': 0.0,
            'kd': 0.2,

            'base_speed': 0.15,
            'min_speed': 0.05,

            'slowdown': 0.6,

            'max_angular': 1.5,

            # Kecepatan putar ketika mengambil
            # keputusan di persimpangan.
            'intersection_angular': 0.8,

            # Lama robot berbelok ketika
            # memilih kanan di persimpangan.
            'intersection_turn_time': 0.75,

            # Setelah berbelok, robot diberi waktu
            # untuk kembali membaca garis.
            'intersection_cooldown': 0.8,

            # Berapa lama 000 boleh terjadi
            # sebelum robot benar-benar berhenti.
            'lost_timeout': 1.5,

            'rate': 20.0,
        }

        for name, value in defaults.items():

            self.declare_parameter(
                name,
                value
            )

        p = self.get_parameter

        self.pid = PID(
            p('kp').value,
            p('ki').value,
            p('kd').value,
            output_limit=p(
                'max_angular'
            ).value,
        )

        # Kondisi sensor.
        self.ir = {
            'left': False,
            'center': False,
            'right': False,
        }

        self.sensor_ready = {
            'left': False,
            'center': False,
            'right': False,
        }

        # Subscribe 3 sensor IR.
        for side in self.ir:

            self.create_subscription(
                Int32,
                f'/ir_{side}',
                lambda msg, s=side:
                    self.ir_callback(msg, s),
                10,
            )

        # Publisher ke robot.
        self.pub = self.create_publisher(
            Twist,
            '/cmd_vel',
            10,
        )

        # Data PID.
        self.last_error = 0.0
        self.last_seen = None
        self.last_time = None

        # Status.
        self.started_logged = False
        self.lost_warned = False

        # Status persimpangan.
        self.intersection_active = False
        self.intersection_start = None
        self.last_intersection = None

        self.create_timer(
            1.0 / p('rate').value,
            self.step,
        )

    def ir_callback(
        self,
        msg: Int32,
        side: str,
    ):

        self.ir[side] = bool(msg.data)

        self.sensor_ready[side] = True

    def intersection_detected(self):

        return (
            self.ir['left']
            and self.ir['center']
            and self.ir['right']
        )

    def step(self):

        # Tunggu ketiga sensor siap.
        if not all(
            self.sensor_ready.values()
        ):
            return

        now = self.get_clock().now()

        if self.last_time is None:

            self.last_time = now
            self.last_seen = now

            return

        dt = (
            now - self.last_time
        ).nanoseconds * 1e-9

        if dt <= 0.0:
            return

        self.last_time = now

        p = self.get_parameter

        cmd = Twist()

        # ==================================================
        # 1. PERSIMPANGAN
        # ==================================================

        if self.intersection_active:

            elapsed = (
                now - self.intersection_start
            ).nanoseconds * 1e-9

            # PRIORITAS: BEL0K KANAN
            #
            # Saat 111, robot berputar ke kanan.
            if elapsed < p(
                'intersection_turn_time'
            ).value:

                cmd.linear.x = 0.03

                cmd.angular.z = -p(
                    'intersection_angular'
                ).value

                self.pub.publish(cmd)

                return

            # Selesai berbelok.
            self.intersection_active = False
            self.last_intersection = now

            self.pid.reset()

            self.get_logger().info(
                'Persimpangan selesai, '
                'kembali mengikuti garis.'
            )

        # ==================================================
        # 2. DETEKSI PERSIMPANGAN BARU
        # ==================================================

        is_intersection = (
            self.intersection_detected()
        )

        cooldown_ok = (
            self.last_intersection is None
            or
            (
                (
                    now - self.last_intersection
                ).nanoseconds * 1e-9
                >
                p(
                    'intersection_cooldown'
                ).value
            )
        )

        if (
            is_intersection
            and cooldown_ok
        ):

            self.intersection_active = True
            self.intersection_start = now

            self.pid.reset()

            self.get_logger().info(
                'Persimpangan terdeteksi '
                '(111). Memilih arah KANAN.'
            )

            cmd.linear.x = 0.03

            cmd.angular.z = -p(
                'intersection_angular'
            ).value

            self.pub.publish(cmd)

            return

        # ==================================================
        # 3. FOLLOW LINE
        # ==================================================

        err = line_error(
            self.ir['left'],
            self.ir['center'],
            self.ir['right'],
        )

        if err is not None:

            if not self.started_logged:

                self.get_logger().info(
                    'Garis terdeteksi! '
                    'Robot mulai berjalan.'
                )

                self.started_logged = True

            self.last_seen = now
            self.last_error = err
            self.lost_warned = False

            # PID steering.
            cmd.angular.z = -self.pid.compute(
                err,
                dt,
            )

            # Perlambat ketika belok.
            cmd.linear.x = max(
                p('min_speed').value,
                p('base_speed').value
                *
                (
                    1.0
                    -
                    p('slowdown').value
                    *
                    abs(err)
                ),
            )

        # ==================================================
        # 4. GARIS HILANG
        # ==================================================

        else:

            self.pid.reset()

            if self.last_seen is None:

                self.last_seen = now

            lost = (
                now - self.last_seen
            ).nanoseconds * 1e-9

            # Robot masih diberi waktu untuk
            # melewati bagian kosong sesaat.
            if lost < p(
                'lost_timeout'
            ).value:

                direction = (
                    -1.0
                    if self.last_error > 0
                    else 1.0
                )

                cmd.linear.x = p(
                    'min_speed'
                ).value

                cmd.angular.z = (
                    direction
                    *
                    p('intersection_angular').value
                    * 0.5
                )

            # Jika benar-benar terlalu lama
            # tidak menemukan garis:
            #
            # ROBOT BERHENTI.
            else:

                cmd.linear.x = 0.0
                cmd.angular.z = 0.0

                if not self.lost_warned:

                    self.get_logger().warn(
                        'Garis hilang terlalu lama. '
                        'Robot berhenti.'
                    )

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
