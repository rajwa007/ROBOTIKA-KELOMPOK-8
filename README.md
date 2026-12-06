# Simulasi Robot Line Follower 3-Sensor IR (ROS 2 Humble & Gazebo Classic)

Proyek simulasi robot *differential drive* pengikut garis (*line follower*) menggunakan **ROS 2 Humble** dan **Gazebo Classic**. Robot mendeteksi garis lintasan hitam di atas lantai putih menggunakan 3 sensor optik/IR (kiri, tengah, kanan) dan mengendalikan kecepatan roda melalui algoritma **PID Controller**.

## Anggota Kelompok 8
* **Arifa Maulidda** (`25/560862/PA/23640`)
* **Nova Rista Amalia** (`25/563705/PA/23716`) — Lingkungan Simulasi Gazebo & Generator Lintasan Prosedural
* **Rajwa Farrasah Putri** (`25/567707/PA/23964`) — Desain Model URDF Robot & Kontroler PID
* **Nayna Zaliah Febriana Manurung** (`25/568988/PA/24006`) — Integrasi Sensor IR 3 Titik

## Cara Menjalankan Simulasi

    cd ~/ROBOTIKA-KELOMPOK-8
    colcon build
    source install/setup.bash
    ros2 launch line_follower sim.launch.py

Pilihan variasi lintasan lain:

    ros2 launch line_follower sim.launch.py track:=straight
    ros2 launch line_follower sim.launch.py track:=s_curve
    ros2 launch line_follower sim.launch.py track:=sharp_turn
