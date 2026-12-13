libcamera tidak bisa di install melalui apt-get dan harus build from source, menggunakan :
1. CLone
```shell
git clone \
  --branch v0.8.0 \
  --depth 1 \
  https://git.libcamera.org/libcamera/libcamera.git
```

2. Meson setup build libcamera
```shell
meson setup build \
  --prefix="$HOME/workspace/molly-camera/install" \
  --libdir=lib \
  --buildtype=release \
  -Dpipelines=rpi/vc4 \
  -Dipas=rpi/vc4 \
  -Dcam=enabled \
  -Dqcam=disabled \
  -Dgstreamer=disabled \
  -Ddocumentation=disabled \
  -Dtest=false
```
Param Description:
| Parameter | Fungsi |
|---|---|
| `--prefix` | Instalasi lokal tanpa mengubah `/usr` |
| `--libdir=lib` | Mempermudah pengaturan lokasi library |
| `release` | Optimasi performa |
| `rpi/vc4` | Pipeline yang digunakan Raspberry Pi 4 kamu |
| `cam=enabled` | Menyediakan utility pengujian kamera |
| `qcam=disabled` | Menghindari kebutuhan GUI |
| `gstreamer=disabled` | Mengurangi dependency build |

3. Compile menggunakan ninja dengan membatasi jumlah pararel
```shell
ninja -C build -j2
```
3.1 Compile alternatif command kalo keabisan RAM
```shell
ninja -C build -j1
```

4.1 Testing camera
```shell
export MOLLY_CAMERA="$HOME/your-workspace/root-dir-libcamera/install"
```
```shell
export PATH="$MOLLY_CAMERA/bin:$PATH"
export LD_LIBRARY_PATH="$MOLLY_CAMERA/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
```

4.2 Check binary cumera
```shell
which cam
```
```shell
ldd "$(which cam)" | grep libcamera
```

4.3 Check capture frame
```shell
cam -c 1 --capture=30
```

4.4 Integration ROS2
```shell
ldd "$(ros2 pkg prefix camera_ros)/lib/camera_ros/camera_node" \
  | grep libcamera
```

4.5 Ros Check (please use tmux)
```shell
tmux new -t robot
```

4.5.1 Panel 1
```shell
LIBCAMERA_LOG_LEVELS='IPAManager:DEBUG,IPAProxy:DEBUG' \
ros2 run camera_ros camera_node --ros-args \
  -p width:=640 \
  -p height:=480 \
  -p format:=XRGB8888
```

4.5.2 Panel 2
```shell
ros2 topic hz /camera/image_raw
```
