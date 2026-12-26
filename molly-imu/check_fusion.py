#!/usr/bin/env python3
"""Passive ROS 2 check for Molly. No motor commands, parameter writes or TF publication."""
from collections import defaultdict, deque
from math import isfinite
from statistics import median
from time import monotonic


def project_z(q, v):
    """Third row of the sensor-to-base rotation matrix."""
    x, y, z, w = q.x, q.y, q.z, q.w
    return (2*(x*z-y*w)*v.x + 2*(y*z+x*w)*v.y
            + (1-2*(x*x+y*y))*v.z)


def classify(v, w):
    if abs(v) < .01 and abs(w) < .025:
        return 'diam'
    if abs(v) < .025 and abs(w) > .15:
        return 'kiri' if w > 0 else 'kanan'
    return 'transisi'


def report(groups, filtered):
    print('\nMedian per kelompok odom. Kecepatan sudut dalam rad/s, az dalam m/s².')
    print('Gerak       n    odom     gx      gy      gz    gz_base  az_base')
    for label in ('diam', 'kiri', 'kanan'):
        rows = groups[label]
        if len(rows) < 10:
            print(f'{label:<8} {len(rows):4}   sampel kurang')
            continue
        values = [median(col) for col in zip(*rows)]
        print(f'{label:<8} {len(rows):4} ' + ' '.join(f'{a:+7.3f}' for a in values))
        if label != 'diam':
            print('  Tanda gyro di base_link ' +
                  ('searah odom' if values[0]*values[4] > 0 else 'belum searah atau nol'))
    print('EKF untuk stamp yang sama persis (odom, gyro_base, ekf dalam rad/s)')
    for label in ('diam','kiri','kanan'):
        pairs = filtered[label]
        if len(pairs) >= 10:
            print(f'{label:<8} {len(pairs):4} ' + ' '.join(f'{median(c):+7.3f}' for c in zip(*pairs)))
        else:
            print(label, 'pasangan EKF kurang', len(pairs))
    print('Arah kiri/kanan dikelompokkan menurut odom. Pastikan arah fisik sesuai.')


def main():
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformListener, TransformException
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu

    rclpy.init()
    node = rclpy.create_node('molly_yaw_check')
    buf = Buffer()
    listener = TransformListener(buf, node)
    groups = defaultdict(list)
    pending = {}
    filtered = defaultdict(list)
    match = {}
    def record(key, slot, val):
        items = match.setdefault(key, [None, None])
        items[slot] = val
        if len(match) > 150:
            match.pop(next(iter(match)))
        if None not in items:
            label, w, gz = items[0]
            filtered[label].append((w, gz, items[1]))
            match.pop(key, None)
    rates = defaultdict(lambda: deque(maxlen=100))
    last = [None, 0]
    state = ['menunggu data', 0]
    topics = ('/odom', '/imu/data_raw', '/odometry/filtered')

    def receive(i, msg):
        rates[i].append(monotonic())
        stamp = msg.header.stamp
        key = (stamp.sec, stamp.nanosec)
        if i == 2:
            if isfinite(msg.twist.twist.angular.z):
                record(key, 1, msg.twist.twist.angular.z)
            return
        pair = pending.setdefault(key, [None, None])
        pair[i] = msg
        if len(pending) > 150:
            pending.pop(next(iter(pending)))
        od, imu = pair
        if od is None or imu is None:
            return
        pending.pop(key, None)
        state[1] = monotonic()
        try:
            tf = buf.lookup_transform(od.child_frame_id, imu.header.frame_id, Time())
        except TransformException as err:
            state[0] = str(err)
            return
        q = tf.transform.rotation
        gy = imu.angular_velocity
        w = od.twist.twist.angular.z
        label = classify(od.twist.twist.linear.x, w)
        state[0] = label
        if label != last[0]:
            last[:] = [label, monotonic()]
        if label == 'transisi' or monotonic() - last[1] < .35:
            return
        row = (w, gy.x, gy.y, gy.z, project_z(q, gy), project_z(q, imu.linear_acceleration))
        if all(map(isfinite, row)):
            groups[label].append(row)
            record(key, 0, (label, w, row[4]))

    def show():
        def hz(times):
            if len(times) < 2 or monotonic()-times[-1] > 1:
                return '--'
            return f'{(len(times)-1)/max(1e-9,times[-1]-times[0]):.1f}'
        status = state[0] if monotonic()-state[1] < 1 else 'menunggu pasangan stamp odom/IMU'
        print('Hz odom/imu/ekf ' + '/'.join(hz(rates[i]) for i in range(3))
              + ' | ' + status + ' | n diam/kiri/kanan '
              + '/'.join(str(len(groups[k])) for k in ('diam','kiri','kanan')), flush=True)

    for i, topic in enumerate(topics):
        node.create_subscription(Imu if i == 1 else Odometry, topic,
                                 lambda msg, i=i: receive(i, msg), qos_profile_sensor_data)
    node.create_timer(1.0, show)
    print('Pantau pasif. Ctrl+C untuk ringkasan. Gunakan teleop terpisah untuk berhenti.')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        report(groups, filtered)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
