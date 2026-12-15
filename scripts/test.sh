#!/usr/bin/env bash
# Модульні тести алгоритмічного ядра з покриттям; симуляція не потрібна.
cd "$(dirname "${BASH_SOURCE[0]}")/../src/uav_maze" || exit 1
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q -p pytest_cov \
  -p no:cacheprovider --cov=uav_maze.core --cov-report=term-missing test "$@"
