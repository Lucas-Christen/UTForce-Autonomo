#!/usr/bin/env python3
"""Analise offline da telemetria do piloto (CSV de formula_autonomy/telemetry.py).

Uso: analyze_tracking.py <telemetria.csv> [<pilot.log>]
Imprime: atraso do atuador (correlacao cruzada delta_meas x delta_cmd), estatisticas do feedback de
guinada (saturacao em +-0.12), erro lateral medio, e o contexto dos 3 s anteriores a cada anti-stuck.
"""
import re
import sys

import numpy as np


def load(path):
    data = np.genfromtxt(path, delimiter=',', names=True, dtype=None, encoding='utf-8')
    return data


def lag_seconds(t, cmd, meas, max_lag_s=1.0):
    dt = np.median(np.diff(t))
    n = int(max_lag_s / dt)
    cmd = cmd - cmd.mean()
    meas = meas - meas.mean()
    best, best_lag = -np.inf, 0
    for lag in range(0, n + 1):
        c = np.dot(cmd[:len(cmd) - lag], meas[lag:]) if lag else np.dot(cmd, meas)
        if c > best:
            best, best_lag = c, lag
    return best_lag * dt, dt


def main():
    d = load(sys.argv[1])
    t = d['t'].astype(float)
    v = d['v'].astype(float)
    cmd = d['delta_cmd'].astype(float)
    meas = d['delta_meas'].astype(float)
    fb = d['delta_fb'].astype(float)
    ff = d['delta_ff'].astype(float)
    moving = v > 1.0

    lag, dt = lag_seconds(t[moving], cmd[moving], meas[moving])
    print(f"amostras: {len(t)} (dt mediano {dt*1000:.0f} ms) | em movimento: {moving.sum()}")
    print(f"H1 atraso atuador (delta_meas vs delta_cmd): {lag*1000:.0f} ms")
    err = meas[moving] - cmd[moving]
    print(f"   erro delta_meas - delta_cmd: media {np.mean(err):+.4f} rad, rms {np.sqrt(np.mean(err**2)):.4f} rad")
    sat = np.mean(np.abs(fb[moving]) >= 0.119)
    print(f"H3 feedback de guinada: |fb| medio {np.mean(np.abs(fb[moving])):.4f} rad, saturado (>=0.12) em {100*sat:.1f}% dos ciclos")
    print(f"   |ff| medio {np.mean(np.abs(ff[moving])):.4f} rad; K_us final {d['kus'][-1]}")
    e_lat = d['e_lat']
    e_ok = np.array([float(x) for x in e_lat if str(x) not in ('', 'nan')])
    if len(e_ok):
        print(f"erro lateral |e_lat| (centerline Delaunay a <1 m): media {e_ok.mean():.3f} m, p95 {np.percentile(e_ok, 95):.3f} m")

    if len(sys.argv) > 2:
        log = open(sys.argv[2], encoding='utf-8', errors='replace').read()
        hits = [(float(m.group(1)) * 1e-9 if len(m.group(1)) > 12 else float(m.group(1)), m.group(2))
                for m in re.finditer(r"\[(\d+\.\d+)\] \[autonomous_pilot\]: ⚠️ \[ANTI-STUCK.*?em \(([-\d.]+, [-\d.]+)\)", log)]
        print(f"\nanti-stuck no log: {len(hits)}")
        for th, pos in hits[:10]:
            w = (t > th - 3.0) & (t <= th)
            if w.sum() == 0:
                continue
            print(f" - t={th:.1f}s pos={pos}: v {v[w].mean():.2f} m/s | kappa_target medio {d['kappa_target'][w].astype(float).mean():+.3f} "
                  f"| delta_cmd {cmd[w].mean():+.3f} | delta_meas {meas[w].mean():+.3f} | fb {fb[w].mean():+.3f} "
                  f"| e_lat {np.mean([float(x) for x in e_lat[w] if str(x) not in ('', 'nan')] or [np.nan]):.2f} m "
                  f"| front_min {d['zone_front_min'][w].astype(float).min():.2f} m")


if __name__ == '__main__':
    main()
