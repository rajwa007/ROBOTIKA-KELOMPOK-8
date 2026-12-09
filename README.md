# Simulasi Robot Line Follower 3-Sensor IR (ROS 2 Humble & Gazebo Classic)

Proyek simulasi robot *differential drive* pengikut garis (*line follower*) menggunakan **ROS 2 Humble** dan **Gazebo Classic**. Robot mendeteksi garis lintasan hitam di atas lantai putih menggunakan 3 sensor optik/IR (kiri, tengah, kanan) dan mengendalikan kecepatan roda melalui algoritma **PID Controller** hingga berhenti otomatis di target **FINISH**.

## Anggota Kelompok 8 & Pembagian Tugas
- **Rajwa Farrasah Putri** (`25/567707/PA/23964`) — `line_follower_description` (Desain Model Robot, URDF, Roda & Sensor)
- **Nova Rista Amalia** (`25/563705/PA/23716`) — `track_generator.py` (Lingkungan Simulasi Gazebo & Generator Lintasan `kelompok8`)
- **Nayna Zaliah Febriana Manurung** (`25/568988/PA/24006`) — `ir_sensor_node.py` (Simulasi Sensor Infrared 3 Titik)
- **Arifa Maulidda** (`25/560862/PA/23640`) — `controller.py` + `pid_core.py` (Kontrol Line Follower & Tuning PID)

## Alur Arsitektur Sistem

```text
Orang 1 (Rajwa)
Robot (URDF)
  │
  ├───────────────────┐
  ▼                   ▼
Orang 3 (Nayna)     Orang 2 (Nova)
IR Sensor           Track (Gazebo)
  │
  ▼
Orang 4 (Arifa)
Controller (PID)
  │
  ▼
/cmd_vel
  │
  ▼
Robot

## Cara Menjalankan Simulasi

    cd ~/ROBOTIKA-KELOMPOK-8
    colcon build
    source install/setup.bash
    ros2 launch line_follower sim.launch.py

Pilihan variasi lintasan lain:

    ros2 launch line_follower sim.launch.py track:=straight
    ros2 launch line_follower sim.launch.py track:=s_curve
    ros2 launch line_follower sim.launch.py track:=sharp_turn
