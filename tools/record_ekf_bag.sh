#!/usr/bin/env bash
# Grava um ros2 bag durante uma corrida headless com localization:=ekf, para depuracao offline do filtro.
# Uso: tools/record_ekf_bag.sh [--duration 300] [--out-dir <dir>] [--gazebo-args "localization:=ekf_can gnss_sigma:=1.5"]
#                              [--params <pilot.yaml>] [--pilot-args "overlay:=<yaml>"]
set -o pipefail
DURATION=300; OUT=""; GZ_ARGS=""; PILOT_PARAMS=""; PILOT_ARGS=""
while [ $# -gt 0 ]; do case "$1" in --duration) DURATION="$2"; shift 2;; --out-dir) OUT="$2"; shift 2;; --gazebo-args) GZ_ARGS="$2"; shift 2;; --params) PILOT_PARAMS="$2"; shift 2;; --pilot-args) PILOT_ARGS="$2"; shift 2;; *) echo "arg? $1"; exit 2;; esac; done
REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OUT="${OUT:-$REPO_DIR/.integration/bags/ekf_$(date +%Y%m%d-%H%M%S)}"; mkdir -p "$OUT"
source /opt/ros/jazzy/setup.bash; source "${ROS2_WS:-$HOME/dev/ros2_ws}/install/setup.bash"; export QT_QPA_PLATFORM=offscreen
if pgrep -f "gz sim" >/dev/null 2>&1; then echo "[abort] ja existe um 'gz sim' rodando (outra sessao publicaria /odom e contaminaria o teste)"; exit 3; fi
PIDS=()
cleanup() { for p in "${PIDS[@]:-}"; do [ -n "$p" ] && kill -INT "$p" 2>/dev/null; done; sleep 6
  for p in "${PIDS[@]:-}"; do [ -n "$p" ] || continue; for c in $(pgrep -P "$p"); do kill -KILL "$c" 2>/dev/null; done; kill -KILL "$p" 2>/dev/null; done
  pkill -f "gz sim" 2>/dev/null; pkill -f parameter_bridge 2>/dev/null; pkill -f robot_state_publisher 2>/dev/null
  pkill -f ekf_node 2>/dev/null; pkill -f sensor_cov_relay 2>/dev/null; pkill -f "formula_gazebo/wheel_odometry" 2>/dev/null; pkill -f "formula_gazebo/gnss_sim" 2>/dev/null; pkill -f "formula_autonomy/gnss_enu" 2>/dev/null; pkill -f vehicle_sensor_adapter 2>/dev/null
  pkill -f localization_eval 2>/dev/null; pkill -f "formula_autonomy/autonomous_pilot" 2>/dev/null; sleep 1; }
trap cleanup EXIT
ros2 launch formula_gazebo gazebo.launch.py headless:=true rviz:=false localization:=ekf $GZ_ARGS > "$OUT/sim.log" 2>&1 & PIDS+=($!)
for i in $(seq 1 40); do timeout 3 ros2 topic echo --once /odom >/dev/null 2>&1 && break; sleep 1; done
ros2 bag record -o "$OUT/bag" --use-sim-time /odom /ground_truth/odom /odom_wheel/measured /odom_wheel/cov /imu/data/cov /gnss/odom /gps/fix /odometry/gps /odometry/local /imu/data_fused /vehicle/wheel_speeds /vehicle/steering_angle /vehicle/slip /gps/vel /odometry/landmarks /cmd_vel /localization/ate > "$OUT/bag.log" 2>&1 & PIDS+=($!)
sleep 3
ros2 launch formula_autonomy pilot.launch.py ${PILOT_PARAMS:+params_file:=$PILOT_PARAMS} $PILOT_ARGS > "$OUT/pilot.log" 2>&1 & PIDS+=($!)
echo "[bag] gravando por ${DURATION}s em $OUT ..."; sleep "$DURATION"
cleanup; trap - EXIT
ls -la "$OUT/bag" 2>/dev/null | tail -3; echo "[bag] pronto: $OUT"
