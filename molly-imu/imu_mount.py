#!/usr/bin/env python3
"""Estimasi RPY imu_joint Molly dari dua sumbu rotasi. Hanya subscribe /imu/data_raw."""
from math import acos, atan2, degrees, hypot, isfinite
from statistics import median
from time import monotonic
from threading import Thread, Lock


def dot(a, b):
    return sum(x*y for x, y in zip(a, b))


def cross(a, b):
    x, y, z = a
    u, v, w = b
    return y*w-z*v, z*u-x*w, x*v-y*u


def unit(v):
    length = hypot(*v)
    if length < 1e-6:
        raise ValueError("Vektor terlalu kecil.")
    return tuple(x/length for x in v)


def angle(a, b):
    return degrees(acos(max(-1., min(1., dot(unit(a), unit(b))))))


def med(vs):
    return tuple(map(median, zip(*vs)))


def check(rows):
    if len(rows) < 20 or rows[-1][0] - rows[0][0] < 1.:
        raise ValueError("Data kurang. Pastikan /imu/data_raw aktif dan rekam lebih lama.")
    if any(not (0 < b[0]-a[0] < .20) for a, b in zip(rows, rows[1:])):
        raise ValueError("Timestamp tak berurutan atau jeda >=200 ms. Coba di Pi.")


def motion(rows, bias, name, limits):
    check(rows)
    gyros = [tuple(w-b for w, b in zip(row[1], bias)) for row in rows]
    if max(hypot(*med(gyros[:5])), hypot(*med(gyros[-5:]))) > .05:
        raise ValueError(name + " harus diawali dan diakhiri diam.")
    total = [0., 0., 0.]
    travel = 0.
    for i in range(1, len(rows)):
        dt = rows[i][0]-rows[i-1][0]
        rate = [(a+b)*.5 for a, b in zip(gyros[i-1], gyros[i])]
        if hypot(*rate) < .035:
            continue
        travel += dt*hypot(*rate)
        for j in range(3):
            total[j] += dt*rate[j]
    mag = hypot(*total)
    print(f"{name:10s} {len(rows):4d} sampel, rotasi bersih sekitar {degrees(mag):.1f}°")
    if not limits[0] <= degrees(mag) <= limits[1] or mag < .93*travel:
        raise ValueError(name + " kurang satu arah atau sudut di luar rentang uji.")
    return unit(total)


def pair(first, second, label):
    # Transformasi sumbu putaran balik ke arah putaran pertama.
    neg = tuple(-x for x in second)
    err = angle(first, neg)
    print(f"Selisih arah sumbu {label} pergi dan balik {err:.1f}°")
    if err > 6.:
        raise ValueError("Arah tidak berulang. Cek dudukan, kabel, dan sumbu gerak.")
    return unit(tuple(a+b for a, b in zip(first, neg)))


def solve(still, left, right, up, down):
    check(still)
    bias = med(r[1] for r in still)
    gravity = med(r[2] for r in still)
    if hypot(*bias) > .05 or max(hypot(*r[1]) for r in still) > .10:
        raise ValueError("Gyro belum diam. Tunggu kalibrasi saat boot.")
    # Basis robot, dinyatakan dalam koordinat gyro. Kiri = +Z, hidung naik = -Y.
    z = pair(motion(left, bias, 'kiri', (25, 135)),
             motion(right, bias, 'kanan', (25, 135)), 'vertikal')
    y_hint = pair(motion(down, bias, 'turun', (8, 32)),
                  motion(up, bias, 'naik', (8, 32)), 'poros roda')
    sep = angle(y_hint, z)
    grav_err = angle(gravity, z)
    print(f"Sudut antarsumbu {sep:.1f}°, beda vertikal gyro dan akselerometer {grav_err:.1f}°")
    if abs(sep-90.) > 7.:
        raise ValueError("Sumbu tidak cukup tegak lurus. Cek gerakan dan permukaan.")
    if not 8.8 < hypot(*gravity) < 10.8 or grav_err > 8.:
        raise ValueError("Cek orientasi relatif kedua chip, bias akselerometer dan dudukan.")
    x = unit(cross(y_hint, z))
    y = unit(cross(z, x))
    # R berisi baris x,y,z. R mengubah vektor dari imu_link ke base_link.
    # URDF menggunakan R = Rz(yaw) Ry(pitch) Rx(roll).
    # Saat bagian depan naik, proyeksi specific force pada X harus bertambah.
    nose = med(r[2] for r in up[-6:])
    if dot(x, unit(nose)) - dot(x, unit(gravity)) < .08:
        raise ValueError("Arah depan belum cocok. Cek sumbu kedua chip dan gerakan naik.")
    rpy = atan2(z[1], z[2]), atan2(-z[0], hypot(z[1], z[2])), atan2(y[0], x[0])
    print('Sumbu atas dalam koordinat gyro', *(round(a, 5) for a in z))
    print('RPY (derajat)', *(round(degrees(a), 2) for a in rpy))
    print('Kandidat khusus atribut rpy milik imu_joint (radian)')
    print('rpy="' + ' '.join(f'{a:.7f}' for a in rpy) + '"')
    return rpy


def main():
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu
    rclpy.init()
    node = rclpy.create_node('molly_imu_mount')
    lock = Lock()
    buf = []
    last = [0.]
    def callback(msg):
        if msg.header.frame_id != 'imu_link' or msg.angular_velocity_covariance[0] == -1:
            return
        def xyz(v):
            return v.x, v.y, v.z
        stamp = msg.header.stamp
        g, a = xyz(msg.angular_velocity), xyz(msg.linear_acceleration)
        if not all(map(isfinite, g+a)):
            return
        with lock:
            last[0] = monotonic()
            buf.append((stamp.sec+1e-9*stamp.nanosec, g, a))
    node.create_subscription(Imu, '/imu/data_raw', callback, qos_profile_sensor_data)
    running = [True]
    def spin():
        while running[0] and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.1)
    worker = Thread(target=spin, daemon=True)
    worker.start()
    def capture(prompt):
        input('\nSiapkan ' + prompt + '. Tekan Enter untuk mulai. ')
        with lock:
            if monotonic()-last[0] > .5:
                raise ValueError("Belum ada IMU baru dengan frame imu_link. Periksa topic dan domain.")
            buf.clear()
        input('Rekam sekarang. Diam 1 detik, lakukan instruksi sekali, diam 1 detik, Enter. ')
        with lock:
            rows = list(buf)
            if monotonic()-last[0] > .5:
                raise ValueError("Aliran IMU berhenti.")
        check(rows)
        return rows
    try:
        print("Matikan daya motor, hentikan teleop dan LiDAR. Biarkan bridge dan IMU aktif.")
        print("Posisi awal di lantai datar. Pandang dari atas. Gerakkan chassis perlahan.")
        print("Gunakan alas putar bila roda sulit diputar. Jangan paksa gearbox.")
        still = capture("Molly diam 4 detik di posisi normal")
        left = capture("putar kiri 45–90° mendatar, lalu tahan")
        right = capture("putar kanan mendatar ke arah awal")
        up = capture("angkat depan 12–18° perlahan pada poros kedua roda belakang, lalu tahan")
        down = capture("turunkan depan perlahan ke posisi semula")
        solve(still, left, right, up, down)
    finally:
        running[0] = False
        worker.join(timeout=1.)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    try:
        main()
    except (KeyboardInterrupt, EOFError):
        print('Dibatalkan.')
    except ValueError as exc:
        raise SystemExit('Belum ada kandidat. ' + str(exc))
