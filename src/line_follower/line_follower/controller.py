import rclpy

from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Int32

from line_follower.pid_core import PID, line_error


class LineFollowerController(Node):

    def __init__(self):
        super().__init__('line_follower_controller')

        # ==================================================
        # PARAMETER
        # ==================================================

        self.declare_parameter('kp', 1.5)
        self.declare_parameter('ki', 0.0)
        self.declare_parameter('kd', 0.2)

        self.declare_parameter('base_speed', 0.12)
        self.declare_parameter('min_speed', 0.04)

        self.declare_parameter('max_angular', 1.5)

        # Kecepatan ketika mengambil keputusan
        self.declare_parameter('turn_speed', 0.03)
        self.declare_parameter('turn_angular', 0.7)

        # Lama belok
        self.declare_parameter('turn_time', 0.65)

        # Jeda setelah melewati persimpangan
        self.declare_parameter('intersection_cooldown', 1.0)

        # Recovery ketika garis hilang
        self.declare_parameter('search_speed', 0.01)
        self.declare_parameter('search_angular', 0.5)
        self.declare_parameter('lost_timeout', 3.0)

        self.declare_parameter('rate', 20.0)

        p = self.get_parameter

        # ==================================================
        # PID
        # ==================================================

        self.pid = PID(
            p('kp').value,
            p('ki').value,
            p('kd').value,
            output_limit=p('max_angular').value
        )

        # ==================================================
        # SENSOR
        # ==================================================

        self.ir = {
            'left': False,
            'center': False,
            'right': False
        }

        self.sensor_ready = {
            'left': False,
            'center': False,
            'right': False
        }

        for side in self.ir:

            self.create_subscription(
                Int32,
                f'/ir_{side}',
                lambda msg, s=side:
                    self.sensor_callback(msg, s),
                10
            )

        # ==================================================
        # CMD VEL
        # ==================================================

        self.pub = self.create_publisher(
            Twist,
            '/cmd_vel',
            10
        )

        # ==================================================
        # DATA FOLLOW LINE
        # ==================================================

        self.last_error = 0.0
        self.last_direction = 0

        self.last_seen = None
        self.last_time = None

        # ==================================================
        # DATA PERSIMPANGAN
        # ==================================================

        self.in_intersection = False

        self.intersection_start = None

        self.last_intersection = None

        # Mencegah satu persimpangan dihitung berkali-kali
        self.intersection_locked = False

        # Nomor persimpangan
        self.intersection_count = 0

        # Arah yang sedang dipilih
        self.current_direction = None

        # ==================================================
        # URUTAN RUTE
        #
        # L = kiri
        # S = lurus
        # R = kanan
        #
        # GANTI SESUAI LINTASAN FINAL
        # ==================================================

        self.route = [
            'S',
            'L',
            'S',
            'R',
            'S',
            'L'
        ]

        # ==================================================
        # TIMER
        # ==================================================

        self.create_timer(
            1.0 / p('rate').value,
            self.control_loop
        )

        self.get_logger().info(
            'Line follower controller aktif.'
        )

    # ======================================================
    # SENSOR
    # ======================================================

    def sensor_callback(self, msg, side):

        self.ir[side] = bool(msg.data)

        self.sensor_ready[side] = True

    # ======================================================
    # DETEKSI PERSIMPANGAN
    # ======================================================

    def is_intersection(self):

        return (
            self.ir['left']
            and self.ir['center']
            and self.ir['right']
        )

    # ======================================================
    # PILIH ARAH
    # ======================================================

    def get_next_direction(self):

        if self.intersection_count < len(self.route):

            direction = self.route[
                self.intersection_count
            ]

        else:

            # Kalau rute sudah habis,
            # jangan kembali memilih kanan.
            #
            # Robot mencoba lurus.
            direction = 'S'

        self.intersection_count += 1

        return direction

    # ======================================================
    # PERINTAH BELOK
    # ======================================================

    def turn_command(self):

        p = self.get_parameter

        cmd = Twist()

        cmd.linear.x = p('turn_speed').value

        # -----------------------------------------------
        # KIRI
        # -----------------------------------------------

        if self.current_direction == 'L':

            cmd.angular.z = (
                p('turn_angular').value
            )

        # -----------------------------------------------
        # KANAN
        # -----------------------------------------------

        elif self.current_direction == 'R':

            cmd.angular.z = -(
                p('turn_angular').value
            )

        # -----------------------------------------------
        # LURUS
        # -----------------------------------------------

        else:

            cmd.linear.x = (
                p('base_speed').value
            )

            cmd.angular.z = 0.0

        return cmd

    # ======================================================
    # FOLLOW LINE
    # ======================================================

    def follow_line(self, dt):

        p = self.get_parameter

        cmd = Twist()

        error = line_error(
            self.ir['left'],
            self.ir['center'],
            self.ir['right']
        )

        # --------------------------------------------------
        # GARIS TERDETEKSI
        # --------------------------------------------------

        if error is not None:

            self.last_seen = (
                self.get_clock().now()
            )

            self.last_error = error

            # Ingat arah garis
            if error < -0.1:

                self.last_direction = -1

            elif error > 0.1:

                self.last_direction = 1

            # PID
            cmd.angular.z = -self.pid.compute(
                error,
                dt
            )

            # Perlambatan ketika membelok
            cmd.linear.x = max(
                p('min_speed').value,
                p('base_speed').value
                *
                (
                    1.0
                    -
                    0.6 * abs(error)
                )
            )

            return cmd

        # --------------------------------------------------
        # GARIS HILANG
        # --------------------------------------------------

        if self.last_seen is None:

            lost_time = 0.0

        else:

            lost_time = (
                self.get_clock().now()
                - self.last_seen
            ).nanoseconds * 1e-9

        self.pid.reset()

        # Masih boleh mencari
        if lost_time < p('lost_timeout').value:

            cmd.linear.x = p(
                'search_speed'
            ).value

            # Terakhir garis di kiri
            if self.last_direction < 0:

                cmd.angular.z = p(
                    'search_angular'
                ).value

            # Terakhir garis di kanan
            elif self.last_direction > 0:

                cmd.angular.z = -p(
                    'search_angular'
                ).value

            # Belum diketahui
            else:

                cmd.angular.z = p(
                    'search_angular'
                ).value

        # Kalau terlalu lama hilang
        else:

            cmd.linear.x = 0.0
            cmd.angular.z = 0.0

        return cmd

    # ======================================================
    # MAIN CONTROL
    # ======================================================

    def control_loop(self):

        # Tunggu sensor
        if not all(self.sensor_ready.values()):
            return

        now = self.get_clock().now()

        # Inisialisasi waktu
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

        # ==================================================
        # STATUS SENSOR
        # ==================================================

        intersection = self.is_intersection()

        # Kalau sudah keluar dari 111,
        # persimpangan bisa dideteksi lagi.
        if not intersection:

            self.intersection_locked = False

        # ==================================================
        # SEDANG MEMILIH JALUR
        # ==================================================

        if self.in_intersection:

            elapsed = (
                now - self.intersection_start
            ).nanoseconds * 1e-9

            p = self.get_parameter

            if elapsed < p('turn_time').value:

                cmd = self.turn_command()

                self.pub.publish(cmd)

                return

            # Selesai mengambil arah
            self.in_intersection = False

            self.last_intersection = now

            self.pid.reset()

            self.get_logger().info(
                'Keluar dari persimpangan.'
            )

        # ==================================================
        # DETEKSI PERSIMPANGAN BARU
        # ==================================================

        p = self.get_parameter

        cooldown_ok = (
            self.last_intersection is None
            or
            (
                now - self.last_intersection
            ).nanoseconds * 1e-9
            >
            p('intersection_cooldown').value
        )

        if (
            intersection
            and not self.intersection_locked
            and cooldown_ok
        ):

            self.intersection_locked = True

            self.in_intersection = True

            self.intersection_start = now

            self.current_direction = (
                self.get_next_direction()
            )

            self.pid.reset()

            self.get_logger().info(
                f'Persimpangan '
                f'{self.intersection_count}: '
                f'pilih '
                f'{self.current_direction}'
            )

            self.pub.publish(
                self.turn_command()
            )

            return

        # ==================================================
        # NORMAL FOLLOW LINE
        # ==================================================

        cmd = self.follow_line(dt)

        self.pub.publish(cmd)


# ==========================================================
# MAIN
# ==========================================================

def main(args=None):

    rclpy.init(args=args)

    node = LineFollowerController()

    try:

        rclpy.spin(node)

    except KeyboardInterrupt:

        pass

    finally:

        stop = Twist()

        node.pub.publish(stop)

        node.destroy_node()

        rclpy.shutdown()


if __name__ == '__main__':

    main()
