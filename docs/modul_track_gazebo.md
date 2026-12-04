# Modul Lingkungan Simulasi & Lintasan (Kontribusi Orang 2)

## 1. Deskripsi Tugas
Bertanggung jawab atas integrasi simulator Gazebo Classic pada ROS 2 Humble serta pengembangan generator lintasan prosedural pada `src/line_follower/line_follower/track_generator.py` dan `src/line_follower/launch/sim.launch.py`.

## 2. Arsitektur & Desain Teknis
* **Generator SDF Prosedural:** Seluruh variasi lintasan dibentuk secara matematis dari kumpulan titik koordinat (*waypoints*) menjadi model SDF 1.6 statis yang dikirim ke layanan `/spawn_entity` milik Gazebo.
* **Standarisasi Titik Awal:** Setiap lintasan dimulai pada koordinat global `(0.0, 0.0)` dengan arah `yaw = 0.0 rad` (+X), sehingga robot langsung berada tepat di atas garis saat simulasi dimulai.
* **Kesesuaian dengan Sensor Robot:** Lebar garis hitam ditetapkan sebesar `7 cm` (`0.07 m`) menyesuaikan konfigurasi 3 sensor IR pada robot (`y = +6 cm, 0 cm, -6 cm`) agar tidak terjadi *blind spot* di antara sensor.
* **Optimasi Fisika & Kontras Optik:** Alas arena menggunakan permukaan datar berwarna putih (`RGB: 0.95`) dengan properti `<collision>`, sedangkan garis hitam (`RGB: 0.02`) dirender tipis (`1 mm`) sebagai `<visual>` agar roda tidak tersangkut.

## 3. Variasi Lintasan Tersedia
* `straight`: Garis lurus sepanjang `4.0 m` untuk kalibrasi awal sensor dan parameter `Kp`.
* `oval`: Lintasan tertutup dengan 2 jalur lurus (`2.0 m`) dan 2 belokan radius `1.0 m` untuk uji kestabilan *loop*.
* `s_curve`: Lintasan sinusoidal sepanjang `5.0 m` dengan amplitudo `0.65 m` untuk uji belokan kiri-kanan beruntun (`Kd`).
* `sharp_turn`: Lintasan poligon tertutup dengan sudut siku `90 derajat` untuk uji tikungan ekstrem.
