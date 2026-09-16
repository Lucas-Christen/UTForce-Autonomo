#!/usr/bin/env bash
# Estudo A/B do estimador de K_us (plano P1): roda N corridas por modo com telemetria CSV e resume.
# Uso: tools/kus_ab_study.sh [--runs 2] [--duration 150] [--out-dir .integration/kus_ab] [--modes "vehicle tracking_trim"]
set -o pipefail
RUNS=2; DURATION=150; OUT=""; MODES="vehicle tracking_trim"
while [ $# -gt 0 ]; do case "$1" in
  --runs) RUNS="$2"; shift 2;; --duration) DURATION="$2"; shift 2;; --out-dir) OUT="$2"; shift 2;;
  --modes) MODES="$2"; shift 2;;
  *) echo "arg desconhecido $1"; exit 2;; esac; done
REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OUT="${OUT:-$REPO_DIR/.integration/kus_ab_$(date +%Y%m%d-%H%M%S)}"; mkdir -p "$OUT"
BASE="$REPO_DIR/formula_autonomy/config/pilot.yaml"
for mode in $MODES; do
  for i in $(seq 1 "$RUNS"); do
    d="$OUT/${mode}_$i"; mkdir -p "$d"
    sed -e "s/kus_estimator: .*/kus_estimator: $mode/" -e "s#telemetry_csv: .*#telemetry_csv: \"$d/telemetry.csv\"#" "$BASE" > "$d/pilot.yaml"
    echo "=== $mode run $i ==="
    "$REPO_DIR/tools/integration_test.sh" --duration "$DURATION" --params "$d/pilot.yaml" --out-dir "$d" --min-laps 1 --max-anti-stuck 99 > "$d/integration.out" 2>&1
    python3 - "$d/summary.json" <<'PY'
import json,sys; s=json.load(open(sys.argv[1])); print(f"  laps={s['lap_count']} recon={s['recon_lap_s']} best={s['best_lap_s']} anti_stuck={s['anti_stuck']} kus={s['kus_final_deg_g']}")
PY
    [ -f "$d/telemetry.csv" ] && python3 "$REPO_DIR/tools/analyze_tracking.py" "$d/telemetry.csv" "$d/pilot.log" | tee "$d/analysis.txt"
  done
done
echo "resultados em $OUT"
