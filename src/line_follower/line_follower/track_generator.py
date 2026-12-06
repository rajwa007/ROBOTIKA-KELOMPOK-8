#!/usr/bin/env python3

"""
track_generator.py
Pembuat lintasan prosedural untuk simulasi Line Follower
di Gazebo Classic (ROS 2 Humble).
"""

import math
import os

import rclpy
from rclpy.node import Node
from gazebo_msgs.srv import SpawnEntity
from geometry_msgs.msg import Pose


DEFAULT_LINE_WIDTH = 0.07


def get_track_waypoints(track_type: str = 'challenge') -> list[tuple[float, float]]:
    waypoints: list[tuple[float, float]] = []

    if track_type == 'kelompok8':
        return [
            (0.0, 0.0),    # Lingkaran Start (posisi awal robot)
            (1.0, 0.0),    # Percabangan bawah
            (2.7, 0.0),    # Loop kotak kanan-bawah
            (2.7, -1.25),
            (1.0, -1.25),
            (1.0, 0.0),    # Kembali ke percabangan bawah
            (1.0, 0.6),    # Naik ke percabangan atas
            (-0.15, 0.6),  # Loop kotak kiri-atas
            (-0.15, 1.35),
            (1.0, 1.35),
            (1.0, 0.6),    # Kembali ke percabangan atas
            (2.1, 0.6),    # Kotak Finish
        ]

    if track_type == 'straight':
        waypoints = [
            (-0.5, 0.0),
            (0.0, 0.0),
            (1.0, 0.0),
            (2.0, 0.0),
            (3.0, 0.0),
            (4.0, 0.0),
        ]

    elif track_type == 'oval':
        straight_len = 2.0
        radius = 1.0
        arc_steps = 28

        waypoints.append((-0.5, 0.0))
        waypoints.append((0.0, 0.0))
        waypoints.append((straight_len, 0.0))

        for i in range(1, arc_steps + 1):
            angle = -math.pi / 2.0 + (math.pi * i / arc_steps)
            x = straight_len + radius * math.cos(angle)
            y = radius + radius * math.sin(angle)
            waypoints.append((x, y))

        waypoints.append((-0.5, 2.0 * radius))

        for i in range(1, arc_steps + 1):
            angle = math.pi / 2.0 + (math.pi * i / arc_steps)
            x = -0.5 + radius * math.cos(angle)
            y = radius + radius * math.sin(angle)
            waypoints.append((x, y))

    elif track_type == 's_curve':
        length = 5.0
        steps = 60
        amplitude = 0.65

        waypoints.append((-0.5, 0.0))

        for i in range(steps + 1):
            t = i / steps
            x = t * length
            y = amplitude * math.sin(
                2.0 * math.pi * t
            ) * (1.0 - math.exp(-5.0 * t))

            waypoints.append((x, y))

    elif track_type == 'sharp_turn':
        waypoints = [
            (-0.4, 0.0),
            (0.0, 0.0),
            (2.2, 0.0),
            (2.2, 1.8),
            (0.8, 1.8),
            (0.8, 1.0),
            (-0.4, 1.0),
            (-0.4, 0.0),
        ]

    elif track_type == 'challenge':
        # ==========================================
        # TRACK CHALLENGE
        #
        # START -> C1 -> loop kotak -> C2 -> FINISH
        #
        # Robot mulai menghadap +X.
        # C1 = lanjut lurus masuk ke loop.
        # C2 = belok kanan menuju FINISH.
        # ==========================================

        waypoints = [

            # ==============================
            # START -> C1
            # ==============================
            (0.0, 0.0),
            (0.6, 0.0),
            (1.2, 0.0),          # C1

            # ==============================
            # SISI ATAS
            # ==============================
            (2.0, 0.0),
            (3.0, 0.0),

            # Belokan kanan
            (3.5, -0.3),

            # ==============================
            # SISI KANAN
            # ==============================
            (3.5, -1.0),
            (3.5, -1.6),

            # ==============================
            # SISI BAWAH
            # ==============================
            (3.0, -1.6),
            (2.0, -1.6),
            (1.5, -1.6),

            # ==============================
            # SISI KIRI
            # ==============================
            (1.2, -1.3),
            (1.2, -0.7),

            # ==============================
            # KEMBALI KE C2
            # ==============================
            (1.2, 0.0),          # C2
            (1.2, 0.5),

            # ==============================
            # BELOK KANAN -> FINISH
            # ==============================
            (1.3, 0.7),
            (1.5, 0.8),
            (2.0, 0.8),
            (2.6, 0.8),          # FINISH
        ]

    else:
        raise ValueError(
            f"Tipe lintasan '{track_type}' tidak dikenal. "
            "Pilihan tersedia: "
            "'straight', 'oval', 's_curve', "
            "'sharp_turn', 'challenge'."
        )

    return waypoints


def is_point_on_track(
    px: float,
    py: float,
    track_type: str = 'challenge',
    line_width: float = DEFAULT_LINE_WIDTH,
) -> bool:

    waypoints = get_track_waypoints(track_type)
    if track_type == 'kelompok8':
        return [
            {
                'name': 'start_circle',
                'shape': 'cylinder',
                'x': 0.0,
                'y': 0.0,
                'yaw': 0.0,
                'radius': 0.18,
                'length': 0.36,
                'width': 0.36,
            },
            {
                'name': 'finish_square',
                'shape': 'box',
                'x': 2.1,
                'y': 0.6,
                'yaw': 0.0,
                'length': 0.32,
                'width': 0.32,
            },
        ]
    half_width = line_width / 2.0

    for i in range(len(waypoints) - 1):
        x1, y1 = waypoints[i]
        x2, y2 = waypoints[i + 1]

        dx = x2 - x1
        dy = y2 - y1
        len_sq = dx * dx + dy * dy

        if len_sq < 1e-9:
            dist = math.hypot(px - x1, py - y1)
        else:
            t = max(
                0.0,
                min(
                    1.0,
                    ((px - x1) * dx + (py - y1) * dy) / len_sq,
                ),
            )

            closest_x = x1 + t * dx
            closest_y = y1 + t * dy

            dist = math.hypot(
                px - closest_x,
                py - closest_y,
            )

        if dist <= half_width:
            return True

    return False


def generate_track_sdf(
    track_type: str = 'challenge',
    line_width: float = DEFAULT_LINE_WIDTH,
    arena_size: float = 8.0,
) -> str:

    waypoints = get_track_waypoints(track_type)
    segments_xml = []

    for idx in range(len(waypoints) - 1):
        x1, y1 = waypoints[idx]
        x2, y2 = waypoints[idx + 1]

        dx = x2 - x1
        dy = y2 - y1

        seg_len = math.hypot(dx, dy)

        if seg_len < 1e-5:
            continue

        render_len = seg_len + (line_width * 0.45)

        mid_x = (x1 + x2) / 2.0
        mid_y = (y1 + y2) / 2.0

        yaw = math.atan2(dy, dx)

        segment = f"""
      <visual name="line_seg_{idx}">
        <pose>
          {mid_x:.4f} {mid_y:.4f} 0.0015 0 0 {yaw:.4f}
        </pose>

        <geometry>
          <box>
            <size>
              {render_len:.4f} {line_width:.4f} 0.001
            </size>
          </box>
        </geometry>

        <material>
          <ambient>0.02 0.02 0.02 1</ambient>
          <diffuse>0.02 0.02 0.02 1</diffuse>
          <specular>0.0 0.0 0.0 1</specular>
        </material>
      </visual>
"""

        segments_xml.append(segment)

    all_segments = "\n".join(segments_xml)

    return f"""<?xml version="1.0" ?>

<sdf version="1.6">

  <model name="line_follower_track_{track_type}">

    <static>true</static>

    <link name="track_link">

      <collision name="arena_collision">

        <pose>
          1.5 1.0 0.0005 0 0 0
        </pose>

        <geometry>
          <box>
            <size>
              {arena_size} {arena_size} 0.001
            </size>
          </box>
        </geometry>

        <surface>
          <friction>
            <ode>
              <mu>1.0</mu>
              <mu2>1.0</mu2>
            </ode>
          </friction>
        </surface>

      </collision>

      <visual name="arena_visual">

        <pose>
          1.5 1.0 0.0005 0 0 0
        </pose>

        <geometry>
          <box>
            <size>
              {arena_size} {arena_size} 0.001
            </size>
          </box>
        </geometry>

        <material>
          <ambient>0.95 0.95 0.95 1</ambient>
          <diffuse>0.95 0.95 0.95 1</diffuse>
          <specular>0.05 0.05 0.05 1</specular>
        </material>

      </visual>

      {all_segments}

    </link>

  </model>

</sdf>
"""


class TrackGeneratorNode(Node):

    def __init__(self):

        super().__init__('track_generator')

        self.declare_parameter(
            'track_type',
            'challenge'
        )

        self.declare_parameter(
            'line_width',
            DEFAULT_LINE_WIDTH
        )

        self.declare_parameter(
            'save_sdf_path',
            ''
        )

        track_type = (
            self.get_parameter(
                'track_type'
            ).get_parameter_value().string_value
        )

        line_width = (
            self.get_parameter(
                'line_width'
            ).get_parameter_value().double_value
        )

        save_path = (
            self.get_parameter(
                'save_sdf_path'
            ).get_parameter_value().string_value
        )

        self.get_logger().info(
            f"Membuat lintasan '{track_type}' "
            f"(lebar garis: {line_width * 100:.1f} cm)..."
        )

        sdf_content = generate_track_sdf(
            track_type=track_type,
            line_width=line_width,
        )

        if save_path:

            os.makedirs(
                os.path.dirname(
                    os.path.abspath(save_path)
                ),
                exist_ok=True,
            )

            with open(
                save_path,
                'w',
                encoding='utf-8'
            ) as f:

                f.write(sdf_content)

            self.get_logger().info(
                f"File SDF disimpan ke: {save_path}"
            )

        self.client = self.create_client(
            SpawnEntity,
            '/spawn_entity'
        )

        while not self.client.wait_for_service(
            timeout_sec=2.0
        ):

            self.get_logger().info(
                'Menunggu layanan Gazebo '
                '/spawn_entity aktif...'
            )

        self.spawn_track(
            track_type,
            sdf_content
        )

    def spawn_track(
        self,
        track_type: str,
        sdf_content: str
    ):

        req = SpawnEntity.Request()

        req.name = f'track_{track_type}'
        req.xml = sdf_content
        req.robot_namespace = ''

        req.initial_pose = Pose()
        req.reference_frame = 'world'

        future = self.client.call_async(req)

        rclpy.spin_until_future_complete(
            self,
            future
        )

        if (
            future.result() is not None
            and future.result().success
        ):

            self.get_logger().info(
                f"Lintasan '{track_type}' "
                "berhasil dimuat di Gazebo!"
            )

        else:

            msg = (
                future.result().status_message
                if future.result()
                else 'Timeout'
            )

            self.get_logger().error(
                f"Gagal memuat lintasan: {msg}"
            )


def main(args=None):

    rclpy.init(args=args)

    node = TrackGeneratorNode()

    node.destroy_node()

    rclpy.shutdown()


if __name__ == '__main__':
    main()
