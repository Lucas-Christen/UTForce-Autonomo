#!/usr/bin/env python3
"""Avalia a medida de pose por landmarks (P9) gravada num bag: /odometry/landmarks x /ground_truth/odom x /odom.

Uso: python3 tools/analyze_landmark_bag.py .integration/bags/<run>/bag

Responde: (1) quantas medidas o piloto publicou e com que cadencia; (2) erro da MEDIDA por landmarks contra o
ground truth (se ela e melhor que o EKF sem landmarks, o problema e so a taxa de associacao); (3) erro do /odom
antes/depois de cada medida; (4) covariancia do /odom (gate adaptativo depende dela).
"""
import math
import sys
from collections import defaultdict
from pathlib import Path

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def read_bag(path, topics):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
    data = defaultdict(list)
    while reader.has_next():
        topic, raw, _t_ns = reader.read_next()
        if topic in topics:
            m = deserialize_message(raw, types[topic])
            data[topic].append(m)
    return data


def yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def arrays(msgs):
    t = np.array([m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 for m in msgs])
    x = np.array([m.pose.pose.position.x for m in msgs])
    y = np.array([m.pose.pose.position.y for m in msgs])
    th = np.array([yaw(m.pose.pose.orientation) for m in msgs])
    cxx = np.array([m.pose.covariance[0] for m in msgs])
    return t, x, y, th, cxx


def interp(ts, vs, t):
    return np.interp(t, ts, vs)


def ang(a):
    return np.arctan2(np.sin(a), np.cos(a))


def main():
    bag = Path(sys.argv[1])
    d = read_bag(bag, {'/odometry/landmarks', '/ground_truth/odom', '/odom', '/odometry/gps'})
    gt = arrays(d['/ground_truth/odom'])
    od = arrays(d['/odom'])
    print(f"ground truth: {len(gt[0])} msgs, /odom: {len(od[0])} msgs, /odometry/gps: {len(d['/odometry/gps'])}")
    t0 = gt[0][0]

    # covariancia do /odom (gate adaptativo)
    sig = np.sqrt(np.clip(od[4], 0, None))
    print(f"/odom sigma_x: min={sig.min():.3f} p50={np.median(sig):.3f} p90={np.percentile(sig, 90):.3f} max={sig.max():.3f} "
          f"| amostras com cov<=0: {(od[4] <= 0).sum()}  cov>=1e4: {(od[4] >= 1e4).sum()}")

    # erro do /odom por janela de 30 s
    ex = od[1] - interp(gt[0], gt[1], od[0]); ey = od[2] - interp(gt[0], gt[2], od[0])
    e = np.hypot(ex, ey)
    print("\n/odom erro de posicao por janela (m):")
    for a in np.arange(0, od[0][-1] - t0, 30.0):
        m = (od[0] - t0 >= a) & (od[0] - t0 < a + 30.0)
        if m.sum():
            print(f"  t={a:5.0f}-{a+30:<5.0f} media={e[m].mean():.3f} max={e[m].max():.3f}")

    lm = d['/odometry/landmarks']
    if not lm:
        print("\nSem /odometry/landmarks no bag.")
        return
    L = arrays(lm)
    print(f"\n/odometry/landmarks: {len(L[0])} medidas em {L[0][-1]-L[0][0]:.0f} s "
          f"(primeira em t={L[0][0]-t0:.0f} s) -> {len(L[0])/max(1e-9, L[0][-1]-L[0][0]):.2f} Hz")
    lx = L[1] - interp(gt[0], gt[1], L[0]); ly = L[2] - interp(gt[0], gt[2], L[0])
    lth = ang(L[3] - interp(gt[0], gt[3], L[0]))
    le = np.hypot(lx, ly)
    # /odom no mesmo instante da medida (estado do EKF que gerou a observacao)
    ox = interp(od[0], od[1], L[0]) - interp(gt[0], gt[1], L[0]); oy = interp(od[0], od[2], L[0]) - interp(gt[0], gt[2], L[0])
    oe = np.hypot(ox, oy)
    print(f"erro da MEDIDA landmarks vs GT: media={le.mean():.3f} p50={np.median(le):.3f} p90={np.percentile(le, 90):.3f} max={le.max():.3f} m"
          f" | yaw medio={np.degrees(np.abs(lth)).mean():.2f} graus")
    print(f"erro do /odom nos mesmos instantes:  media={oe.mean():.3f} p50={np.median(oe):.3f} p90={np.percentile(oe, 90):.3f} max={oe.max():.3f} m")
    better = (le < oe).mean() * 100
    print(f"medida melhor que o EKF em {better:.0f}% dos casos; sigma declarado p50={np.median(np.sqrt(L[4])):.3f} m")
    print("\nprimeiras/ultimas medidas (t, erro_landmark, erro_odom, sigma):")
    idx = list(range(min(6, len(L[0])))) + list(range(max(6, len(L[0]) - 6), len(L[0])))
    for i in idx:
        print(f"  t={L[0][i]-t0:6.1f}  lm={le[i]:.2f} m  odom={oe[i]:.2f} m  sigma={math.sqrt(L[4][i]):.2f}")


if __name__ == '__main__':
    main()
