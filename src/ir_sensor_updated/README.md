# Sensor IR 3 titik untuk line_follower — ROS 2 Humble + Gazebo Fortress

## Penyesuaian terhadap URDF terbaru

URDF terbaru sudah memiliki `ir_left_link`, `ir_center_link`, `ir_right_link` beserta joint-nya. Karena itu file sensor di folder `urdf/` **hanya berisi elemen `<gazebo reference=...>`**. Jangan menambahkan link/joint sensor sekali lagi.

Posisi yang dipakai tetap mengikuti URDF:
- kiri: `(0.27, +0.06, 0.035)`
- tengah: `(0.28, 0, 0.035)`
- kanan: `(0.27, -0.06, 0.035)`

Sensor diputar pitch +90 derajat agar sumbu ray default +X mengarah ke -Z (ke lantai). Range max dinaikkan menjadi 0.08 m karena origin sensor berada pada z=0.035 m relatif terhadap base_link.

## Isi paket

- `line_follower_with_ir.urdf`: URDF terbaru ditambah tiga konfigurasi ray sensor.
- `urdf/ir_*_sensor.xml`: fragmen sensor jika ingin menggabungkan manual.
- `scripts/ir_converter_node.py`: subscriber tiga LaserScan, publisher digital Int32 dan jarak Float32.
- `config/bridge.yaml`: bridge tiga LaserScan Gazebo ke ROS 2 dan `/cmd_vel` ROS 2 ke Gazebo.
- `worlds/sensors_system_plugin.sdf.txt`: system plugin Sensors yang harus dimuat satu kali di dalam `<world>`.

## Penting: keterbatasan ray untuk garis hitam/putih

Ray/LaserScan mengukur jarak ke permukaan. Pada lantai datar, permukaan hitam dan putih yang sama tinggi umumnya menghasilkan jarak yang sama. Jadi threshold jarak **tidak dapat membedakan warna hitam dan putih**. Node ini mempertahankan antarmuka digital `/ir_left`, `/ir_center`, `/ir_right`, tetapi sinyalnya hanya klasifikasi jarak dekat/jauh. Untuk deteksi warna garis yang benar, gunakan sensor reflectance/plugin kustom atau kamera dan pemrosesan citra.

## Jalankan (setelah package dan environment tersedia)

1. Pastikan file world SDF memuat `sensors_system_plugin.sdf.txt` satu kali di dalam `<world>`.
2. Spawn `line_follower_with_ir.urdf` ke world Fortress.
3. Jalankan bridge:

   `ros2 run ros_gz_bridge parameter_bridge --ros-args -p config_file:=/path/to/config/bridge.yaml`

4. Jalankan converter:

   `python3 scripts/ir_converter_node.py --ros-args -p threshold:=0.03`

5. Periksa topic:

   `ros2 topic list`

   `ros2 topic echo /scan_left`

   `ros2 topic echo /ir_left`

Catatan: paket `ros_gz_bridge` harus terpasang dan mendukung Fortress. Pada instalasi Fortress yang memakai nama paket lama, executable bridge mungkin bernama `ros_ign_bridge`; sesuaikan dengan instalasi setempat.
