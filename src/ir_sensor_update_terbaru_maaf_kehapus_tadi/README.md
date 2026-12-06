# IR Sensors - ROS 2 Humble / Gazebo Fortress

Node mengubah tiga `LaserScan.intensities` menjadi digital IR:
`/ir_left`, `/ir_center`, `/ir_right` (`std_msgs/Int32`), dengan 1=hitam dan 0=putih.

PENTING: beri `<laser_retro>0.1</laser_retro>` pada collision marka hitam dan `<laser_retro>0.9</laser_retro>` pada collision lantai putih. Visual hitam saja tidak cukup. Threshold default adalah 0.25. Jika `intensities` kosong, node fail-safe menerbitkan 0 dan memberi error log.

Jalankan:
`python3 scripts/ir_converter_node.py --ros-args --params-file config/ir_sensor_params.yaml`

Lihat README.md di folder utama paket untuk langkah integrasi world dan controller.
