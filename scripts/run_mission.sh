#!/usr/bin/env bash
# Один політ. Використання:
#   ./scripts/run_mission.sh <назва> [scenario:=obstacles] [safety_margin:=0.4] ...
NAME="${1:?вкажіть назву запуску}"; shift
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"
source "$BUILD_WS/install/setup.bash"
OUT="${RESULTS_DIR:-$ROOT/results}/$NAME"
WORK="$BUILD_WS/run/$NAME"          # тут SITL зберігає eeprom.bin і журнали
rm -rf "$WORK"; mkdir -p "$OUT" "$WORK"; cd "$WORK"

setsid ros2 launch uav_maze mission.launch.py output_dir:="$OUT" "$@" > "$WORK/launch.log" 2>&1 &
PID=$!
trap 'kill -INT -- -$PID 2>/dev/null' INT TERM
for _ in $(seq 1 "${WALL_TIMEOUT:-3600}"); do
  kill -0 "$PID" 2>/dev/null || break
  sleep 1
done
# Зупиняємо лише власну групу процесів, інші симуляції не чіпаємо.
kill -INT -- -"$PID" 2>/dev/null; sleep 3; kill -KILL -- -"$PID" 2>/dev/null
[ -f "$OUT/summary.json" ] && grep -E '"(success|duration|replans|min_distance|reason)"' "$OUT/summary.json" \
  || { echo "Політ не завершено, журнал: $WORK/launch.log"; exit 1; }
