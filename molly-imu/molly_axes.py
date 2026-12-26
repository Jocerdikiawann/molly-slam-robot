#!/usr/bin/env python3
"""Molly - Pemeriksaan pasif IMU. Tanpa publikasi, TF, atau akses motor."""
import argparse
import math
from statistics import median
from time import monotonic


def dot(u, v):
    return sum(x*y for x, y in zip(u, v))


def mul(k, v):
    return tuple(k*x for x in v)


def sub(u, v):
    return tuple(a-b for a, b in zip(u, v))


def norm(v):
    return math.hypot(*v)


def unit(v):
    if norm(v) < 1.e-6:
        raise ValueError('Vektor terlalu kecil.')
    return mul(1/norm(v), v)


def cross(u, v):
    a, b, c = u
    x, y, z = v
    return b*z-c*y, c*x-a*z, a*y-b*x


def angle(u, v):
    return math.degrees(math.acos(min(1., max(-1., dot(unit(u), unit(v))))))


def med(rows):
    return tuple(map(median, zip(*rows)))


def fmt(v):
    return ' '.join(f'{x:+.5f}' for x in v)


def p90(v):
    return sorted(v)[int(.9*(len(v)-1))]


def check_time(rows):
    if len(rows) < 20:
        raise ValueError(f'Hanya {len(rows)} sampel. Periksa aliran /imu/data_raw.')
    gaps = [(b[0]-a[0])*1e-9 for a, b in zip(rows, rows[1:])]
    print(f'{len(rows)} sampel, jeda min/maks {min(gaps)*1000:.1f}/{max(gaps)*1000:.1f} ms')
    if min(gaps) <= 0 or max(gaps) >= .2 or sum(gaps) < 1:
        raise ValueError('Jeda ≥200 ms, waktu mundur, atau durasi kurang. Coba di Pi dekat bridge.')


def still(rows):
    check_time(rows)
    bias = med(r[1] for r in rows)
    acc = med(r[2] for r in rows)
    noise = p90([norm(sub(r[1], bias)) for r in rows])
    spread = p90([norm(sub(r[2], acc)) for r in rows])
    print(f'gyro diam {fmt(bias)} rad/s, sebaran P90 {noise:.4f}')
    print(f'acc diam  {fmt(acc)} m/s², |a| {norm(acc):.3f}, sebaran P90 {spread:.3f}')
    if norm(bias) > .05 or noise > .055 or spread > .5:
        raise ValueError('Belum stabil. Periksa dudukan dan boot ESP32 saat diam.')
    if not 8.8 < norm(acc) < 10.8:
        raise ValueError('Magnitudo akselerometer jauh dari g. Cek offset dan satuan.')
    return bias, acc


def turn(rows, bias, label, pitch=False):
    check_time(rows)
    raw = [sub(row[1], bias) for row in rows]
    rates = [med(raw[i-1:i+2]) for i in range(1, len(raw)-1)]
    moving = [w for w in rates if norm(w) > (.055 if pitch else .12)]
    count = len(moving)
    print(f'{label} - sampel gerak {count}, puncak {max(map(norm, rates)):.3f} rad/s')
    if count < (5 if pitch else 12):
        raise ValueError('Gerak terlalu singkat atau lambat. Tunggu teks MULAI, lalu gerakkan satu arah.')
    ref = unit(max(moving, key=norm))
    opposite = sum(dot(w, ref) < 0 for w in moving)/count
    if min(opposite,1-opposite) > .05:
        raise ValueError("Ada dua arah dalam satu rekaman. Jangan kembali dulu. Tunggu SELESAI dan instruksi berikutnya.")
    axis = unit(med(unit(w) for w in moving))
    scatter = median(angle(w, axis) for w in moving)
    reverse = sum(dot(w, axis) < 0 for w in moving)/count
    print(f'Sumbu {fmt(axis)}, sebaran median {scatter:.1f}°, balik arah {100*reverse:.0f}%')
    if scatter > (15 if pitch else 10) or reverse > .05:
        raise ValueError('Gerak tidak satu sumbu. Stabilkan dudukan, putar perlahan tanpa berbalik.')
    return axis


def compare(left, right, acc):
    gap = angle(left, mul(-1, right))
    print(f'Beda sumbu kiri dan kebalikan kanan {gap:.2f}° (batas 6°)')
    if gap > 6:
        raise ValueError('Sumbu berubah saat berputar. Periksa tumpuan, kabel, serta posisi modul.')
    z = unit(sub(left, right))
    delta = angle(acc, z)
    print(f'Vertikal gyro {fmt(z)}\nVertikal acc  {fmt(unit(acc))}')
    print(f'Beda gyro dan acc {delta:.2f}° (batas 8°)')
    if delta > 8:
        raise ValueError('Cek keselarasan sumbu ADXL345 dan ITG3205, bias akselerometer dan tumpuan. Jangan ubah TF dulu.')
    return z


def orientation(z, axis, direction, normal, tilted):
    # Depan naik terhadap posisi awal = putaran -Y. Belakang naik = +Y.
    side = mul(-direction, axis)
    sep = angle(side, z)
    d = angle(normal, tilted)
    print(f'Antarsumbu {sep:.2f}° (target 90° ±7°), perubahan pose {d:.2f}° (8–32°)')
    if abs(sep-90) > 7 or not 8 <= d <= 32:
        raise ValueError('Periksa sumbu melintang dan perubahan sudut relatif terhadap posisi normal.')
    x = unit(cross(side, z))
    y = unit(cross(z, x))
    # Cek arah dengan perubahan gravitasi saat dua posisi statis.
    diff = sub(unit(tilted), unit(normal))
    horizontal = sub(diff, mul(dot(diff, z), z))
    delta = angle(mul(direction, horizontal), x)
    print(f'Selisih arah depan gyro dan acc {delta:.2f}° (batas 12°)')
    if delta > 12:
        raise ValueError('Arah depan tidak cocok. Cek sisi yang dinaikkan, kemiringan samping atau sumbu chip.')
    if math.hypot(z[1],z[2]) < .02:
        raise ValueError('Dekat singularitas RPY. Periksa sumbu sensor secara langsung.')
    return math.atan2(z[1],z[2]), math.atan2(-z[0],math.hypot(z[1],z[2])), math.atan2(y[0],x[0])


def run(args):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Imu
    rclpy.init(args=[])
    node = rclpy.create_node('molly_axes_passive')
    buf = []
    status = ['belum ada pesan']
    def on_imu(msg):
        status[0] = f'frame {msg.header.frame_id!r}'
        if msg.header.frame_id != 'imu_link':
            return
        if msg.angular_velocity_covariance[0] == -1 or msg.linear_acceleration_covariance[0] == -1:
            status[0] = 'gyro atau akselerometer ditandai tidak tersedia'
            return
        t = msg.header.stamp
        g, a = msg.angular_velocity, msg.linear_acceleration
        w, v = (g.x,g.y,g.z), (a.x,a.y,a.z)
        if all(map(math.isfinite, w+v)):
            buf.append((t.sec*10**9+t.nanosec, w, v))
    node.create_subscription(Imu, '/imu/data_raw', on_imu, qos_profile_sensor_data)
    def listen(s):
        end = monotonic()+s
        while monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.05)
    def capture(label, seconds, manual=True):
        print('\n'+label, flush=True)
        if manual:
            input('Enter saat siap. Tunggu MULAI. ')
        buf.clear()
        listen(1.5)
        if not buf:
            raise SystemExit('Tidak menerima IMU valid, '+status[0]+'. Cek bridge, frame dan ROS_DOMAIN_ID.')
        buf.clear()
        print(f'MULAI - {seconds} detik', flush=True)
        listen(seconds)
        print('SELESAI', flush=True)
        return list(buf)
    def repeat(action):
        while True:
            try:
                return action()
            except ValueError as exc:
                print('Tahap gagal —', exc)
                if args.motionless or input('Enter untuk ulang tahap ini, q untuk keluar. ').strip().lower()=='q':
                    raise
    try:
        print('Pasif. Daya motor terputus, IMU aktif. Gunakan alas stabil dan hentikan teleop.')
        bias, acc = repeat(lambda: still(capture('Posisi normal di lantai rata. Diam.',4,not args.motionless)))
        if args.motionless:
            print('Uji diam selesai. Satu posisi tidak menentukan RPY lengkap.')
            return
        def yaw():
            left = repeat(lambda: turn(capture('Putar seluruh robot bersama alas ke kiri 45–90° dari atas. Tahan, jangan kembali dulu.',6),bias,'kiri'))
            right = repeat(lambda: turn(capture('Putar ke kanan kembali ke posisi awal. Tahan.',6),bias,'kanan'))
            return compare(left,right,acc)
        z = repeat(yaw)
        if args.lift is None:
            print('Pemeriksaan vertikal selesai. Belum menghitung RPY. Tidak ada perubahan di ROS.')
            return
        direction = 1 if args.lift=='front' else -1
        def tilt():
            print('Mulai lagi di posisi normal. Gunakan penyangga stabil dan bantuan orang kedua bila perlu.')
            samples = capture(f'Naikkan bagian {args.lift} 12–18° dalam 1–2 detik, lalu tahan hingga SELESAI.',7)
            axis = turn(samples,bias,args.lift,True)
            _, raised = still(samples[-35:])
            return orientation(z,axis,direction,acc,raised)
        rpy = repeat(tilt)
        print('Kembalikan Molly ke posisi normal. Kandidat imu_joint dalam radian, verifikasi sebelum fusion.')
        print('rpy="'+ ' '.join(f'{a:.7f}' for a in rpy)+'"')
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--motionless',action='store_true',help='hanya uji diam')
    mode.add_argument('--lift',choices=['front','back'],help='sisi yang dinaikkan pada tahap tambahan')
    try:
        run(parser.parse_args())
    except (KeyboardInterrupt,EOFError):
        print('Uji dihentikan.')
    except ValueError as exc:
        raise SystemExit('Belum ada kandidat. '+str(exc))
