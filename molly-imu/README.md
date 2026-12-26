# Molly - Catatan kalibrasi IMU dan posisi sensor

## Kapan perlu kalibrasi ulang?

| Perubahan | Yang perlu dilakukan |
|---|---|
| Breadboard bergeser sejajar tanpa berputar | Ukur lagi XYZ IMU, cek orientasi dengan uji diam dan pivot. |
| Modul dibalik, diputar, dipindah ke PCB atau dudukan berubah kemiringan | Ukur XYZ dan RPY IMU. Periksa sumbu kedua chip dan validasi gyro pada dua arah sebelum fusion. |
| Tinggi caster, roda, beban atau sasis berubah | Pastikan semua roda menapak. Ukur ulang kemiringan pelat, bidang LiDAR, dan pose sensor yang ikut berubah terhadap base_link. |
| LiDAR dipindah | Ukur offset ke pusat pemindaian, arah depan dan kerataan bidang scan. Jangan menyalin RPY IMU. |
| Diameter roda, motor, gearbox atau jarak roda berubah | Cek tick per putaran, radius efektif dan jarak antarroda dengan referensi fisik. |
| Hanya menyalakan ulang sistem | Jaga IMU tetap diam saat firmware mengambil bias gyro. Cek saat diam. RPY pemasangan biasanya tetap berlaku bila geometri tetap. |

Kalibrasi bias gyro saat boot menangani nol laju putar. Transformasi pemasangan menangani arah dan lokasi sensor. Perubahan satu hal tidak otomatis mengoreksi yang lain.

## Acuan mekanis

Untuk model planar Molly gunakan titik tengah poros dua roda penggerak belakang sebagai asal base_link. X maju, Y kiri, Z ke atas saat robot berada pada permukaan datar. XYZ dalam meter dan RPY URDF dalam radian. Titik referensi ini harus sama dengan yang dipakai odometry.

1. Letakkan robot dengan baterai dan beban operasi biasa di permukaan datar. Pastikan kedua roda belakang dan caster menyentuh permukaan, sasis tidak bergoyang dan kabel tidak menarik breadboard. Jika caster menggantung, perbaiki tumpuan lebih dulu. Hentikan pengujian gerak jika tidak stabil.
2. Ukur tinggi dua titik pada pelat yang sama di depan dan belakang. Gunakan titik segaris arah maju, bukan dua puncak ban yang diameternya berbeda. Catat jarak horizontal antartitik D.
3. Sudut hidung naik dalam derajat = atan2(tinggi depan − tinggi belakang, D) × 180/π. Gunakan satuan yang sama. Nilai positif berarti depan lebih tinggi. Dalam konvensi ROS sumbu Y ke kiri, gerak hidung naik memberi pitch negatif. Sudut pelat saja tidak menentukan orientasi chip.
4. Ukur juga offset LiDAR ke depan dari poros belakang. Jika posisi berubah, periksa Xacro sebelum membandingkan peta. Ukur kerataan LiDAR sendiri.

## Prosedur singkat

Letakkan `molly_axes.py` di `scripts/`. Jalankan di Pi pada domain ROS yang sama dengan ESP32 Bridge. Hentikan teleop, mapping dan EKF lama untuk pengujian manual. Pisahkan daya penggerak dari suplai logika tanpa mematikan ESP32 dan IMU. Bila bridge sudah aktif, gunakan satu instance saja.

~~~bash
cd ~/workspace/molly-slam-robot
source /opt/ros/jazzy/setup.bash
source install/setup.bash
# Hanya bila bridge belum aktif
ros2 launch robot_bringup robot.launch.py camera:=false lidar:=false
~~~

Di terminal lain dengan environment sama, gunakan tahap yang diperlukan. Setiap perintah berdiri sendiri.

| Perintah | Hasil |
|---|---|
| `python3 scripts/molly_axes.py --motionless` | Empat detik diam untuk memeriksa timestamp, bias, sebaran dan magnitudo percepatan. |
| `python3 scripts/molly_axes.py` | Diam, putar kiri dan kanan secara manual. Bandingkan arah vertikal gyro dan akselerometer dalam sesi yang sama. Belum menghasilkan RPY. |
| `python3 scripts/molly_axes.py --back_lift` | Uji yang sama ditambah satu gerakan menaikkan sisi belakang secara merata. |
| `python3 scripts/molly_axes.py --front_lift` | Alternatif jika sisi depan lebih mudah dinaikkan secara stabil. |

Jangan memaksakan gerakan bila struktur atau komponen tidak aman. Pakai alas datar yang bisa diputar bersama robot agar tidak memaksa gearbox. Untuk setiap putaran, tunggu MULAI, putar mendatar 45–90° satu arah dalam 2–3 detik, lalu tahan hingga SELESAI. Kiri dilihat dari atas. Saat uji tambahan, mulai dari posisi operasi normal. Pilih satu sisi yang aman. Miringkan seluruh robot sekitar 12–18° **relatif terhadap pose awal**, sekitar sumbu melintang. Naikkan dua sisi kiri dan kanan sama tinggi, tahan stabil dengan penyangga hingga SELESAI, lalu kembalikan ke posisi awal. Jangan mengangkat dari sensor atau kabel.

Alat tidak menerbitkan command atau TF, tidak menyunting berkas dan tidak memerlukan ROS Bag. Batas pemeriksaan bersifat diagnostik. Hasil RPY merupakan kandidat untuk validasi. Satu pengukuran gravitasi tidak menentukan arah depan. Gerakan kiri memberikan arah +Z. Gerakan depan naik memberikan −Y, belakang naik memberikan +Y. Baris matriks rotasi sensor ke badan adalah sumbu X, Y, Z badan dalam koordinat sensor.

## Jika ditolak

| Hasil | Tindakan berikutnya |
|---|---|
| Tidak ada data, timestamp mundur, atau jeda ≥200 ms | Periksa `ros2 topic hz /imu/data_raw`, frame imu_link dan domain. Jalankan dekat bridge di Pi. |
| Bias atau sebaran tinggi saat diam | Biarkan stabil ketika boot, cek kekakuan breadboard dan getaran. |
| Sampel gerakan sedikit atau gerakan dua arah | Ulangi tahap yang ditunjuk. Putar sekali setelah MULAI dan tahan sampai SELESAI. |
| Sumbu kiri dan kebalikan kanan berbeda >6° | Periksa perubahan tumpuan, permukaan dan tarikan kabel. |
| Vertikal gyro dan akselerometer berbeda >8° | Bandingkan orientasi chip ADXL345 dan ITG3205, tanda dan urutan sumbu firmware, offset serta kondisi mekanis. Satu TF global tidak menyelaraskan dua vektor yang sudah berbeda sudut. |
| Sudut dua sumbu tidak mendekati 90° atau arah depan gagal | Cek sisi yang dinaikkan dan stabilitas lateral. Pastikan data kedua chip sudah memakai frame yang sama sebelum menyimpulkan RPY. |

Untuk mencatat kegagalan tanpa rosbag, gunakan misalnya `python3 -u scripts/molly_axes.py | tee /tmp/molly-axes.log`. Simpan angka dan pesan penolakan. Jangan mengendurkan ambang hanya untuk mendapatkan angka RPY.

## Verifikasi sebelum memakai EKF

- Pertahankan wheel odometry sebagai sumber TF sementara. Simpan nilai awal joint imu_joint di `robot_description/urdf/molly.urdf.xacro`. Ubah hanya atribut yang diukur. Jangan membalik gyro di firmware dan TF bersamaan.
- Build ulang robot_description, muat environment dan restart robot_state_publisher melalui launch yang biasa digunakan. Verifikasi dengan `ros2 run tf2_ros tf2_echo base_link imu_link`.
- Gunakan yaw_monitor.py atau check_fusion.py milik Molly saat uji gerak terkendali. Pastikan gyro setelah TF mendekati nol saat diam, positif ketika arah fisik kiri dan negatif ketika kanan. Percepatan Z setelah TF saat diam mendekati +9,81 m/s². Bandingkan magnitudo dan konsistensi kedua arah selama pivot stabil.
- Bila validasi gagal, pulihkan konfigurasi sebelumnya dan tetap gunakan roda saja. Aktifkan fusion dalam mode perbandingan setelah validasi. Hanya satu penerbit untuk TF odom ke base_link. Setelah mengubah geometri atau mereset odometry, mulai sesi pemetaan baru dengan nama baru agar peta pembanding tetap tersedia.

## Catatan awal - 26 Desember 2026

Molly memakai GY-85 di breadboard, caster depan dan dua penggerak belakang. Caster menyentuh lantai. Bagian depan sasis lebih tinggi daripada belakang. Sudut pelat belum diukur. Tanda gyro Z mentah kiri negatif dan kanan positif. Estimasi 13–15° sebelumnya belum cukup untuk menetapkan RPY. Uji skrip lama berhenti di tahap kiri dengan 185 sampel dan rotasi bersih 0,0°. Pemeriksaan kemiringan belum berjalan. Saat mengulang, tunggu MULAI, putar seluruh robot satu arah lalu pertahankan posisi hingga tahap kanan. Status kalibrasi pemasangan belum tervalidasi. Pertahankan peta room_v1 sebagai pembanding.

## Riwayat revisi - salin per perubahan

| Data | Nilai |
|---|---|
| Tanggal, revisi PCB atau sasis, foto dan commit | |
| Perubahan dan alasan | |
| Kontak tiga roda, beban dan lantai | |
| Tinggi depan, tinggi belakang dan D (mm) | |
| Sudut pelat dan kerataan LiDAR | |
| XYZ IMU dan LiDAR (m) | |
| RPY lama dan kandidat IMU (rad) | |
| Bias gyro, percepatan diam XYZ, jeda maksimum | |
| Beda arah pivot dan beda gyro–acc (°) | |
| Nilai gyro Z setelah TF saat diam, kiri dan kanan | |
| Hasil, penerbit TF dan cara pemulihan | |
