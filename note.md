## Note

### Pin ESP32
| Kategori | PIN | Aturan Penggunaan |
| -------- | -------- | -------- |
| Input-Only (GPI) | 34, 35, 36 (VP), 39 (VN) |	Hanya bisa membaca sinyal (INPUT). Tidak bisa OUTPUT atau internal PULLUP/PULLDOWN. Aman untuk sensor/encoder yang punya resistor sendiri. |
| Strapping Pins (Booting) |	0, 2, 5, 12, 15 |	Menentukan mode boot ESP32 saat pertama dinyalakan. Hindari memasang beban yang menarik pin ini ke HIGH/LOW saat startup karena bisa menyebabkan ESP32 gagal menyala / stuck di flash mode. |
| Flash Memory Internal |	6, 7, 8, 9, 10, 11	| Terhubung langsung ke chip memory flash onboard. Mengakses pin ini akan membuat program langsung crash/reboot. |
| General Purpose (Bebas)	| 4, 13, 14, 16, 17, 18, 19, 21, 22, 23, 25, 26, 27, 32, 33	| Pin standar yang fleksibel untuk PWM, SPI, I2C, UART, atau Digital I/O. |
| I2C | 21, 22 | I2C pin |

### Command

1. Create new package
```shell
ros2 pkg create molly_localization \
  --build-type ament_cmake \
  --license Apache-2.0
```

2. Generate tf
```shell
ros2 run tf2_tools view_frames
```

3. Robot Launch
```shell
ros2 launch robot_bringup robot.launch.py camera:=false 
```
Additional Params : 
- hardware_port (port esp32 on raspi)
- lidar_port (port rplidar on raspi)

Example
```shell
ros2 launch robot_bringup robot.launch.py camera:=false hardware_port:='/dev/ttyUSB0' lidar_port:='/dev/ttyUSB1'
```

4. EKF Running
```shell
ros2 launch molly_localization ekf.launch.py
```

5. Build package
```shell
colcon build --packages-select package_name --symlink-install
```
Replace package_name dengan package yang mau dibuild, contoh: robot_bringup

6. Teleport Keyboard
```shell
ros2 run teleop_twist_keyboard teleop_twist_keyboard   --ros-args   -p speed:=0.09   -p turn:=0.45   -p stamped:=false
```







