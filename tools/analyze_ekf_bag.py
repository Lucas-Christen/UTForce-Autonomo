#!/usr/bin/env python3
"""Analise offline de um bag da corrida EKF (tools/record_ekf_bag.sh).

Uso: analyze_ekf_bag.py <pasta_do_bag> [--pilot-log pilot.log]
Compara /odom (EKF) x /ground_truth/odom x /odom_wheel/measured: erro de posicao/yaw no tempo,
velocidades (rodas x real x EKF), lacunas de mensagens, e localiza o instante de divergencia,
correlacionando com eventos do piloto (voltas). Imprime tabelas; salva CSVs ao lado do bag.
"""
import argparse
import math
import re
import sys
from pathlib import Path

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def read_bag(path):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id='mcap'),
                rosbag2_py.ConverterOptions('', ''))
    types = {t.name: get_message(t.type) for t in reader.get_all_topics_and_types()}
    data = {name: [] for name in types}
    while reader.has_next():
        topic, raw, t_ns = reader.read_next()
        data[topic].append((t_ns * 1e-9, deserialize_message(raw, types[topic])))
    return data


def yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def odom_arrays(msgs):
    t = np.array([m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 for _, m in msgs])
    x = np.array([m.pose.pose.position.x for _, m in msgs])
    y = np.array([m.pose.pose.position.y for _, m in msgs])
    th = np.array([yaw(m.pose.pose.orientation) for _, m in msgs])
    v = np.array([m.twist.twist.linear.x for _, m in msgs])
    w = np.array([m.twist.twist.angular.z for _, m in msgs])
    return t, x, y, th, v, w


def interp(t_src, v_src, t_dst):
    return np.interp(t_dst, t_src, v_src)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag_dir')
    ap.add_argument('--pilot-log', default=None)
    args = ap.parse_args()
    data = read_bag(args.bag_dir)
    for k, v in sorted(data.items()):
        print(f"{k:28s} {len(v):6d} msgs")

    gt = odom_arrays(data['/ground_truth/odom'])
    ekf = odom_arrays(data['/odom'])
    wh = odom_arrays(data['/odom_wheel/measured']) if data.get('/odom_wheel/measured') else None
    t0 = gt[0][0]
    tg, xg, yg, thg, vg, wg = gt
    te, xe, ye, the, ve, we = ekf

    # --- erro de posicao/yaw do EKF ao longo do tempo (na base de tempo do EKF)
    xg_i, yg_i, thg_i = interp(tg, xg, te), interp(tg, yg, te), interp(tg, thg, te)
    err = np.hypot(xe - xg_i, ye - yg_i)
    dyaw = np.degrees(np.abs((the - thg_i + np.pi) % (2 * np.pi) - np.pi))
    print("\n=== erro EKF x ground truth por janela de 10 s (t relativo ao inicio do bag) ===")
    print(f"{'t[s]':>6} {'err_med[m]':>10} {'err_max[m]':>10} {'yaw[deg]':>9} {'v_ekf':>7} {'v_gt':>7} {'v_rodas':>8} {'w_ekf':>7} {'w_gt':>7}")
    onset = None
    for a in np.arange(0, te[-1] - t0, 10.0):
        m = (te - t0 >= a) & (te - t0 < a + 10)
        if m.sum() < 5:
            continue
        vw = interp(wh[0], wh[4], te[m]).mean() if wh is not None else float('nan')
        print(f"{a:6.0f} {err[m].mean():10.2f} {err[m].max():10.2f} {dyaw[m].mean():9.2f} {ve[m].mean():7.2f} "
              f"{interp(tg, vg, te[m]).mean():7.2f} {vw:8.2f} {we[m].mean():7.3f} {interp(tg, wg, te[m]).mean():7.3f}")
        if onset is None and err[m].max() > 5.0:
            onset = a

    # --- lacunas nas mensagens
    print("\n=== lacunas de mensagens (dt > 0.2 s) ===")
    for name, arr in (('/odom', te), ('/ground_truth/odom', tg)) + ((('/odom_wheel/measured', wh[0]),) if wh is not None else ()):
        dts = np.diff(arr)
        big = np.where(dts > 0.2)[0]
        print(f"{name:24s} dt mediano {np.median(dts)*1000:.0f} ms | lacunas: {len(big)}" +
              (f" | primeiras em t={[round(arr[i]-t0,1) for i in big[:5]]}" if len(big) else ''))
    if data.get('/imu/data/cov'):
        ti = np.array([m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 for _, m in data['/imu/data/cov']])
        dts = np.diff(ti)
        print(f"{'/imu/data/cov':24s} dt mediano {np.median(dts)*1000:.0f} ms | lacunas: {(dts > 0.2).sum()} | stamps nao monotonicos: {(dts < 0).sum()}")

    # --- em torno do onset: velocidade EKF x real e sinal de rodas
    if onset is not None:
        print(f"\n=== divergencia detectada (err_max > 5 m) na janela t={onset:.0f}s ===")
        m = (te - t0 >= onset - 20) & (te - t0 < onset + 20)
        step = max(1, m.sum() // 20)
        idx = np.where(m)[0][::step]
        print(f"{'t':>6} {'err':>7} {'v_ekf':>7} {'v_gt':>7} {'v_rod':>7} {'w_ekf':>7} {'w_gt':>7} {'x_ekf':>8} {'x_gt':>8}")
        for i in idx:
            vw = interp(wh[0], wh[4], [te[i]])[0] if wh is not None else float('nan')
            print(f"{te[i]-t0:6.1f} {err[i]:7.2f} {ve[i]:7.2f} {interp(tg, vg, [te[i]])[0]:7.2f} {vw:7.2f} "
                  f"{we[i]:7.3f} {interp(tg, wg, [te[i]])[0]:7.3f} {xe[i]:8.2f} {xg_i[i]:8.2f}")
    else:
        print("\nsem divergencia > 5 m no bag")

    # --- eventos do piloto
    if args.pilot_log:
        log = Path(args.pilot_log).read_text(errors='replace')
        print("\n=== eventos do piloto (t relativo ao inicio do bag) ===")
        for m in re.finditer(r"\[(\d+)\.(\d+)\] \[autonomous_pilot\]: (🏁|🏎️ RACING LINE CALC|🛑|⚠️)(.*)", log):
            ts = int(m.group(1)) + int(m.group(2)) * 1e-9
            print(f"{ts - t0:7.1f}s  {m.group(3)}{m.group(4)[:70]}")

    # --- pipeline em dois estagios (localization:=ekf_can): EKF local e residuos do GNSS
    if data.get('/odometry/local'):
        tl, xl, yl, thl, vl, wl = odom_arrays(data['/odometry/local'])
        el = np.hypot(xl - interp(tg, xg, tl), yl - interp(tg, yg, tl))
        print("\n=== EKF local (/odometry/local, sem GNSS) x ground truth ===")
        for a in np.arange(0, tl[-1] - t0, 30.0):
            m = (tl - t0 >= a) & (tl - t0 < a + 30)
            if m.sum():
                print(f"  t={a:4.0f}s  err_med {el[m].mean():6.2f} m  err_max {el[m].max():6.2f} m")
    if data.get('/odometry/gps'):
        tgp = np.array([m.header.stamp.sec + m.header.stamp.nanosec * 1e-9 for _, m in data['/odometry/gps']])
        xgp = np.array([m.pose.pose.position.x for _, m in data['/odometry/gps']])
        ygp = np.array([m.pose.pose.position.y for _, m in data['/odometry/gps']])
        rx, ry = xgp - interp(tg, xg, tgp), ygp - interp(tg, yg, tgp)
        print("\n=== residuos GNSS (/odometry/gps x ground truth) ===")
        print(f"  n={len(tgp)}  media x {rx.mean():+.3f} m  y {ry.mean():+.3f} m  |  sigma x {rx.std():.3f}  y {ry.std():.3f}  |  "
              f"|res| p95 {np.percentile(np.hypot(rx, ry), 95):.2f} m")
        print("  (media != 0 indica datum/offset; sigma deve bater com gps_sigma; p95 ~ 2.4*sigma)")

    out = Path(args.bag_dir).parent / 'ekf_error.csv'
    np.savetxt(out, np.column_stack([te - t0, err, dyaw, ve, interp(tg, vg, te)]), delimiter=',',
               header='t,err_m,yaw_err_deg,v_ekf,v_gt', comments='')
    print(f"\nCSV: {out}")


if __name__ == '__main__':
    sys.exit(main())
