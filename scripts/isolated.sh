#!/usr/bin/env bash
# Запускає команду в окремому мережевому просторі, щоб паралельна симуляція
# (порти SITL, DDS, Gazebo Transport) не заважала. Потрібен sudo.
# Приклад: ./scripts/isolated.sh ./scripts/run_mission.sh base
USER_NAME="$(id -un)"
exec sudo --preserve-env=DISPLAY,ARDU_WS,BUILD_WS,RESULTS_DIR,WALL_TIMEOUT \
  unshare --net --mount --pid --fork --mount-proc bash -c '
    mount -t tmpfs tmpfs /dev/shm
    ip link set lo up multicast on
    ip route add 224.0.0.0/4 dev lo
    user="$1"; shift
    exec sudo -u "$user" --preserve-env=DISPLAY,ARDU_WS,BUILD_WS,RESULTS_DIR,WALL_TIMEOUT -H "$@"' \
  _ "$USER_NAME" "$@"
