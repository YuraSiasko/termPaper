#!/usr/bin/env bash
# Спільне середовище. ARDU_WS - робочий простір з ardupilot_gz (типово /opt/ardu_ws).
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
ARDU_WS="${ARDU_WS:-/opt/ardu_ws}"
BUILD_WS="${BUILD_WS:-$HOME/uav_maze_ws}"
source /opt/ros/humble/setup.bash
source "$ARDU_WS/install/setup.bash"
export GZ_VERSION=harmonic
export PATH="$HOME/.local/bin:$PATH"
MODELS="$(ros2 pkg prefix --share ardupilot_gz_description)/models"
export SDF_PATH="${SDF_PATH:+$SDF_PATH:}$MODELS"
