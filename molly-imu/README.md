# Molly • Kalibrasi GY-85 dan uji EKF 2D

Ekstrak ZIP ke ~/molly-imu di Pi. Gunakan direktori kerja ~/workspace/molly-slam-robot. Semua skrip Python di sini hanya membaca ROS. Patch menyesuaikan bridge C++, launch dan dependensi robot_bringup, serta menambah konfigurasi di molly_localization. Firmware, peta, YAML EKF lama dan launch EKF lama tetap utuh.

## 1. Tentukan orientasi dari dua sumbu

Kunci dudukan GY-85 agar tidak bergerak terhadap chassis. Amankan kabel. Hentikan teleop, mapping dan launch lama. Matikan daya penggerak secara terpisah sambil mempertahankan suplai logika ESP32 dan IMU. Gunakan alas datar yang bisa diputar bersama robot. Jangan memaksa gearbox. Pastikan chassis stabil dan komponen tidak akan jatuh saat bagian depan diangkat. Kalau tidak aman untuk dimiringkan, jangan lakukan manuver. Siapkan dua terminal di domain ROS yang sama.

~~~bash
cd ~/workspace/molly-slam-robot
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch robot_bringup robot.launch.py camera:=false lidar:=false
~~~

Di terminal kedua dengan environment ROS sama, jalankan ini.

~~~bash
python3 ~/molly-imu/imu_mount.py
~~~

Setiap tahap dimulai dengan Enter. Diam sebentar, lakukan gerakan satu arah, diam lagi lalu Enter. Jangan melakukan gerakan balik sebelum skrip memintanya. Tahan bagian depan jika sedang terangkat. Bantuan orang kedua memudahkan penekanan Enter.

1. Diam empat detik, semua roda menapak.
2. Putar seluruh robot ke kiri 45–90° mendatar, dilihat dari atas.
3. Putar ke kanan agar kembali.
4. Angkat bagian depan perlahan sekitar 12–18° bertumpu pada sumbu dua roda belakang. Tahan.
5. Turunkan ke posisi semula.

Skrip mengestimasi bias saat diam lalu mengintegrasikan laju gyro dari timestamp bridge. Gerakan kiri memberikan arah +Z robot di koordinat sensor. Gerakan menaikkan hidung adalah rotasi terhadap −Y. Dua arah independen cukup untuk membentuk basis ortonormal dengan X = Y × Z. Baris X, Y, Z ini membentuk matriks yang mengubah vektor gyro ke base_link. Hasil mengasumsikan base_link X maju, Y kiri, Z vertikal saat di lantai datar.

Batas kualitas dalam skrip merupakan pilihan untuk eksperimen ini. Jika ditolak, baca alasannya. Dua chip bisa memakai orientasi berbeda. Jangan menebak sudut apabila sumbu berubah antarsesi atau uji gravitasi gagal. Hasil bisa dipengaruhi bias, sensor longgar, getaran dan gerakan manual yang melenceng. Ulangi bila ragu dan bandingkan arah sumbu atas. Sudut +π dan −π ekuivalen.

## 2. Terapkan koreksi IMU dan periksa melalui TF

Hentikan bringup. Buka robot_description/urdf/molly.urdf.xacro. Pada joint imu_joint ubah hanya atribut rpy pada elemen origin menggunakan baris kandidat radian dari skrip. Pertahankan xyz. Jangan mengubah joint LiDAR dengan angka IMU. Jangan membalik gz di firmware. Simpan RPY lama untuk pemulihan.

~~~bash
colcon build --packages-select robot_description --symlink-install
source install/setup.bash
ros2 launch robot_bringup robot.launch.py camera:=false lidar:=false
~~~

Periksa di terminal kedua.

~~~bash
ros2 run tf2_ros tf2_echo base_link imu_link
~~~

Hentikan tf2_echo. Setelah robot berada di lantai, ruang kosong, dan daya penggerak bisa diputus segera, gunakan teleop seperti biasa untuk pivot singkat di kedua arah. Tekan k untuk meminta nol saat berhenti. Jalankan monitor berikut di terminal terpisah sebelum mulai dan tekan Ctrl+C pada monitor sesudah berhenti.

~~~bash
python3 ~/molly-imu/check_fusion.py
~~~

Pada fase ini hanya tabel pertama diperlukan. Harapannya diam mendekati nol, gz_base positif untuk kiri dan negatif untuk kanan, az_base positif mendekati g ketika diam. Pastikan arah fisik sesuai dengan kelompok odom. Jika satu kelompok terlalu sedikit, uji arah itu lagi. Skrip mengabaikan transisi, memakai median komponen dan tidak mengukur jarak tempuh fisik.

## 3. Bandingkan EKF tanpa mengambil alih TF

Patch disusun terhadap salinan molly-source dan robot_bringup yang dibagikan. Paket molly_localization yang sudah di buat harus sudah menginstal direktori config lewat CMake. Jika git apply --check gagal, jangan paksa. Baca diff untuk menyesuaikan kode lokal. Hentikan bringup dan EKF terpisah sebelum menjalankan launch baru.

~~~bash
cd ~/workspace/molly-slam-robot
git apply --check ~/molly-imu/bringup_ekf.patch && git apply ~/molly-imu/bringup_ekf.patch
~~~

Bila berhasil, lanjutkan.

~~~bash
colcon build --packages-select robot_hardware molly_localization robot_bringup --symlink-install
source install/setup.bash
ros2 launch robot_bringup robot.launch.py camera:=false lidar:=false ekf_mode:=compare
~~~

Bridge tetap menerbitkan /odom dan TF. EKF menerima twist roda dan tiga komponen kecepatan angular, lalu menggunakan mode planar. Tidak ada masukan orientasi atau percepatan. Covariance dari bridge masih perkiraan. Penggunaan /odom sebagai input mempertahankan workflow monitor lama. Di terminal kedua periksa ini.

~~~bash
ros2 param get /esp32_bridge_node publish_tf
ros2 param get /ekf_filter_node publish_tf
ros2 node info /ekf_filter_node
python3 ~/molly-imu/check_fusion.py
~~~

Urutan publish_tf harus true lalu false. Pastikan ada subscription /imu/data_raw dan /odom, tanpa error transform di log. Bandingkan dua arah pivot. Monitor memasangkan timestamp sama persis. Pada versi filter yang menghasilkan stamp lain, tabel kedua bisa kosong meskipun EKF aktif. Cek /odometry/filtered secara langsung jika itu terjadi. Output yang searah saja belum membuktikan IMU difusikan. Periksa juga diagnostik dan subscription. Jangan menjalankan EKF mandiri bersamaan.

## 4. Alihkan TF setelah validasi

Hentikan launch compare dan teleop, pastikan robot diam. Lalu jalankan ini.

~~~bash
ros2 launch robot_bringup robot.launch.py camera:=false ekf_mode:=active
~~~

Periksa publish_tf lagi. Urutannya sekarang false lalu true. Periksa transform yang kontinu dan gunakan SLAM tanpa menyalakan bringup kedua.

~~~bash
ros2 run tf2_ros tf2_echo odom base_link
# Ctrl+C setelah verifikasi
ros2 launch robot_slam mapping.launch.py bringup:=false
~~~

Jika EKF berhenti, mode active kehilangan TF odom ke base_link. Hentikan robot dan launch aktif. Jalankan ulang bringup dengan ekf_mode:=off untuk kembali ke TF roda. Pilihan off adalah default. Untuk membatalkan perubahan kode yang masih sama, gunakan git apply --check -R ~/molly-imu/bringup_ekf.patch lalu git apply -R ~/molly-imu/bringup_ekf.patch. Kembalikan RPY secara manual jika perlu dan build ulang. Mulai sesi mapping baru bila odometry direset.
