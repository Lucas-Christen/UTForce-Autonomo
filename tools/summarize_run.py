#!/usr/bin/env python3
"""Resume uma corrida de integracao (logs do piloto) em JSON e aplica criterios de aceite.

Uso: summarize_run.py <out_dir> [--min-laps N] [--max-anti-stuck N] [--max-safe-stop N]
Codigo de saida: 0 = criterios atendidos; 1 = criterios violados; 2 = log ausente.
"""
import argparse
import json
import re
import sys
from pathlib import Path

LAP_RE = re.compile(r"VOLTA (\d+)(?: \(RECONHECIMENTO\))? CONCLU[IÍ]DA! Tempo: ([\d.]+)s(?: \| Vel\. M[aá]x: ([\d.]+) km/h)?")
KUS_RE = re.compile(r"K_us identificado: ([\d.]+)°/G \(([\d.]+) rad/\(m/s²\)\) com (\d+) amostras")
SPEED_RE = re.compile(r"Vel: *([\d.]+) km/h")
RATE_RE = re.compile(r"^--- (\S+)\n(?:.*?average rate: ([\d.]+)|sem dados)", re.M)


def summarize(out_dir: Path) -> dict:
    pilot = out_dir / 'pilot.log'
    if not pilot.exists():
        return {}
    text = pilot.read_text(encoding='utf-8', errors='replace')
    laps = [{'lap': int(m.group(1)), 'time_s': float(m.group(2)),
             'top_speed_kmh': float(m.group(3)) if m.group(3) else None} for m in LAP_RE.finditer(text)]
    kus = KUS_RE.search(text)
    speeds = [float(s) for s in SPEED_RE.findall(text)]
    racing_laps = [lap['time_s'] for lap in laps if lap['lap'] >= 2]
    summary = {
        'laps': laps,
        'lap_count': len(laps),
        'best_lap_s': min(racing_laps) if racing_laps else None,
        'recon_lap_s': laps[0]['time_s'] if laps else None,
        'anti_stuck': len(re.findall(r'VEÍCULO PRESO|OBSTÁCULO COLADO', text)),
        'safe_stop': text.count('[SAFE_STOP]') // 2 if '[SAFE_STOP]' in text else 0,
        'kus_final_deg_g': float(kus.group(1)) if kus else None,
        'kus_samples': int(kus.group(3)) if kus else None,
        'racing_line_waypoints': (lambda m: int(m.group(1)) if m else None)(re.search(r'CALCULADA COM (\d+) WAYPOINTS', text)),
        'max_speed_kmh': max(speeds) if speeds else None,
        'errors': len(re.findall(r'\[ERROR\]|Traceback', text)) - text.count('ExternalShutdownException') // 2,
        'topic_rates_hz': {},
    }
    sim = out_dir / 'sim.log'
    if sim.exists():
        ates = re.findall(r'\[ATE\] n=\d+ media=([\d.]+) m rms=([\d.]+) m max=([\d.]+) m', sim.read_text(errors='replace'))
        if ates:
            summary['ate_m'] = {'mean': float(ates[-1][0]), 'rms': float(ates[-1][1]), 'max': float(ates[-1][2])}
    if sim.exists():
        kn = re.findall(r'cone derrubado/deslocado: (\S+)', sim.read_text(errors='replace'))
        if kn:
            summary['cones_knocked'] = len(set(kn))
    topics = out_dir / 'topics.log'
    if topics.exists():
        for m in RATE_RE.finditer(topics.read_text(errors='replace')):
            summary['topic_rates_hz'][m.group(1)] = float(m.group(2)) if m.group(2) else None
    return summary


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out_dir')
    ap.add_argument('--min-laps', type=int, default=2)
    ap.add_argument('--max-anti-stuck', type=int, default=0)
    ap.add_argument('--max-safe-stop', type=int, default=0)
    args = ap.parse_args()

    out_dir = Path(args.out_dir)
    summary = summarize(out_dir)
    if not summary:
        print(f"pilot.log nao encontrado em {out_dir}", file=sys.stderr)
        sys.exit(2)

    ok = (summary['lap_count'] >= args.min_laps and summary['anti_stuck'] <= args.max_anti_stuck
          and summary['safe_stop'] <= args.max_safe_stop)
    summary['criteria'] = {'min_laps': args.min_laps, 'max_anti_stuck': args.max_anti_stuck,
                           'max_safe_stop': args.max_safe_stop, 'passed': ok}
    (out_dir / 'summary.json').write_text(json.dumps(summary, indent=2, ensure_ascii=False), encoding='utf-8')
    print(json.dumps(summary, indent=2, ensure_ascii=False))
    print(f"\n[integration] {'PASSOU' if ok else 'FALHOU'} -> {out_dir / 'summary.json'}")
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
