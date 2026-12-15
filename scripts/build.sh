#!/usr/bin/env bash
# Складання пакета в окремому каталозі, щоб не засмічувати репозиторій.
set -e
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"
mkdir -p "$BUILD_WS"
cd "$BUILD_WS"
colcon build --base-paths "$ROOT/src" --packages-select uav_maze
