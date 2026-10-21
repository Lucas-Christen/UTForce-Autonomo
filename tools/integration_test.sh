#!/usr/bin/env bash
# Teste de integracao headless: Gazebo (servidor, sem GUI) + piloto autonomo por N segundos.
# Uso: tools/integration_test.sh [--duration 300] [--params <pilot.yaml>] [--world <nome>] [--out-dir <dir>]
#                                [--min-laps 2] [--max-anti-stuck 0] [--gazebo-args "..."] [--pilot-args "overlay:=<yaml>"]
# Saida: <out-dir>/{sim.log,pilot.log,topics.log,summary.json}; codigo 0 se os criterios forem atendidos.
set -o pipefail

DURATION=300; PARAMS=""; WORLD=""; OUT_DIR=""; MIN_LAPS=2; MAX_STUCK=0; GZ_ARGS=""; PILOT_ARGS=""
while [ $# -gt 0 ]; do
  case "$1" in
    --duration) DURATION="$2"; shift 2;;
    --params) PARAMS="$2"; shift 2;;
    --world) WORLD="$2"; shift 2;;
    --out-dir) OUT_DIR="$2"; shift 2;;
    --min-laps) MIN_LAPS="$2"; shift 2;;
    --max-anti-stuck) MAX_STUCK="$2"; shift 2;;
    --gazebo-args) GZ_ARGS="$2"; shift 2;;
    --pilot-args) PILOT_ARGS="$2"; shift 2;;
    *) echo "argumento desconhecido: $1"; exit 2;;
  esac
done

REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WS_DIR="${ROS2_WS:-$HOME/dev/ros2_ws}"
OUT_DIR="${OUT_DIR:-$REPO_DIR/.integration/$(date +%Y%m%d-%H%M%S)}"
mkdir -p "$OUT_DIR"

# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
# shellcheck disable=SC1091
source "$WS_DIR/install/setup.bash"
export QT_QPA_PLATFORM=offscreen
if pgrep -f "gz sim" >/dev/null 2>&1; then echo "[abort] ja existe um 'gz sim' rodando (outra sessao publicaria /odom e contaminaria o teste)"; exit 3; fi

PIDS=()
cleanup() {
  # 1) SIGINT nos launches (encerram os filhos de forma limpa); 2) filhos remanescentes por PID; 3) por nome
  for p in "${PIDS[@]:-}"; do [ -n "$p" ] && kill -INT "$p" 2>/dev/null; done
  sleep 5
  for p in "${PIDS[@]:-}"; do
    [ -n "$p" ] || continue
    for c in $(pgrep -P "$p" 2>/dev/null); do kill -KILL "$c" 2>/dev/null; done
    kill -KILL "$p" 2>/dev/null
  done
  # padroes livres sao seguros AQUI (a linha de comando deste script nao os contem)
  pkill -f "gz sim" 2>/dev/null; pkill -f "gz-sim" 2>/dev/null
  pkill -f parameter_bridge 2>/dev/null; pkill -f robot_state_publisher 2>/dev/null
  pkill -f "formula_gazebo/odom_to_tf" 2>/dev/null; pkill -f "formula_autonomy/autonomous_pilot" 2>/dev/null
  sleep 1
}
trap cleanup EXIT

WORLD_ARG=""; [ -n "$WORLD" ] && WORLD_ARG="world:=$WORLD"
echo "[integration] Gazebo headless (${WORLD:-track padrao}) ..."
ros2 launch formula_gazebo gazebo.launch.py headless:=true rviz:=false $WORLD_ARG $GZ_ARGS > "$OUT_DIR/sim.log" 2>&1 &
PIDS+=($!)

# espera /odom
for i in $(seq 1 40); do
  if timeout 3 ros2 topic echo --once /odom > /dev/null 2>&1; then break; fi
  sleep 1
done
echo "[integration] /odom ok apos ~${i}s; iniciando piloto ..."

PARAMS_ARG=""; [ -n "$PARAMS" ] && PARAMS_ARG="params_file:=$PARAMS"
ros2 launch formula_autonomy pilot.launch.py $PARAMS_ARG $PILOT_ARGS > "$OUT_DIR/pilot.log" 2>&1 &
PIDS+=($!)

sleep 15
{
  echo "=== topics ==="; ros2 topic list
  for t in /odom /lidar/points /imu/data /sensors/proximity_scan /cmd_vel; do
    echo "--- $t"; timeout 8 ros2 topic hz "$t" --window 20 2>&1 | grep -m1 "average rate" || echo "sem dados"
  done
} > "$OUT_DIR/topics.log" 2>&1

echo "[integration] rodando por ${DURATION}s ..."
sleep "$DURATION"
cleanup; trap - EXIT

python3 "$REPO_DIR/tools/summarize_run.py" "$OUT_DIR" --min-laps "$MIN_LAPS" --max-anti-stuck "$MAX_STUCK"
