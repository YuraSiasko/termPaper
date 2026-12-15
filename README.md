# uav_maze - автономний політ дрона лабіринтом

Курсовий проєкт з дисципліни «Програмно-апаратне забезпечення систем рухомих об'єктів».
Дрон Iris у Gazebo Sim сам злітає, будує карту за 2D LiDAR (SLAM), планує шлях алгоритмом
Weighted A\*, проходить контрольні точки, обходить нові перешкоди і сідає.

**Варіант 23:** маршрут R09, алгоритм C (Weighted A\*, діагональна евристика, 8 сусідів,
вага 1,5), безпечний відступ 0,5 м, гранична швидкість 0,5 м/с, допуск 0,20 м.
Досліджуваний параметр - безпечний відступ (0,4; 0,5; 0,6 м).

> Четверта точка R09 (7,0; 0,8) за старту в (0; 0) потрапляє на стіну x = -7 м. До польоту її
> замінено на (7,8; 0,8), див. `src/uav_maze/config/routes.yaml`.

## Вимоги

- Ubuntu 22.04 (зокрема WSL2), ROS 2 Humble, Gazebo Harmonic;
- робочий простір із зібраними `ardupilot_gz`, `ardupilot_gazebo`, `ardupilot_sitl`
  (типово `/opt/ardu_ws`, інший шлях задає змінна `ARDU_WS`);
- `sudo apt install ros-humble-slam-toolbox ros-humble-topic-tools python3-pytest-cov`.

## Команди

| Дія | Команда |
| --- | --- |
| Складання | `./scripts/build.sh` |
| Політ без перешкод (Т2) | `./scripts/run_mission.sh base` |
| Статична і динамічна перешкоди (Т3, Т4) | `./scripts/run_mission.sh obstacles scenario:=obstacles` |
| Дослід із відступом 0,4 м (Т5) | `./scripts/run_mission.sh margin_04 safety_margin:=0.4` |
| Зупинка | `Ctrl+C` у вікні запуску; після посадки все завершується само |
| Модульні тести | `./scripts/test.sh` |
| Графіки й таблиця | `python3 tools/plot_results.py results docs/figures` |
| Політ із записом кадрів | `./scripts/run_mission.sh base frames_dir:=$HOME/frames/base` |
| Відео з кадрів | `python3 tools/make_video.py ~/frames/base results/base base.mp4 "Базовий політ"` |
| Знімки етапів | `python3 tools/make_snapshots.py ~/frames/obstacles results/obstacles docs/figures/stages.png` |

Якщо на комп'ютері вже працює інша симуляція, запустіть політ в окремому мережевому
просторі: `./scripts/isolated.sh ./scripts/run_mission.sh base`.

Аргументи запуску: `scenario`, `safety_margin`, `max_speed`, `algorithm` (A, B, C, D), `seed`
(0 - нове випадкове місце динамічної перешкоди), `frames_dir` (каталог кадрів камери).

## Структура

```
src/uav_maze/uav_maze/core    алгоритми без ROS: карта, пошук, згладжування, рух, безпека
src/uav_maze/uav_maze/nodes   вузли ROS 2
src/uav_maze/launch           запуск симуляції та місії
src/uav_maze/config           параметри, маршрути, сценарії, SLAM
src/uav_maze/test             модульні тести
scripts                       складання, запуск, тести
tools                         графіки та відео за журналами
```

| Вузол | Відповідальність |
| --- | --- |
| `mission_manager` | зліт, перемикання точок, посадка, аварійне завершення |
| `planner` | карта SLAM + свіжі дані LiDAR, пошук шляху, перевірка блокування |
| `follower` | команди швидкості, зупинка перед перешкодою |
| `safety_monitor` | тайм-аути даних, критична відстань |
| `obstacle_spawner` | статична і випадкова динамічна перешкоди |
| `mission_logger` | телеметрія, події, підсумкові показники |

Результат польоту: `results/<назва>/summary.json`, `events.jsonl`, `track.csv`.

## Результати

Журнали залікових польотів лежать у `results`, зведена таблиця - у `docs/figures/summary.csv`.
Усі польоти завершилися посадкою без зіткнень. Суфікс `_r1` позначає додатковий запуск з тими самими параметрами.

![Обхід перешкод](docs/figures/route_obstacles.png)
![Вплив безпечного відступу](docs/figures/comparison.png)

## Як розширити

- **Новий алгоритм:** клас-нащадок `Planner` у `core/planners.py` і рядок в `ALGORITHMS`.
- **Новий маршрут:** запис у `config/routes.yaml`, параметр `route_id`.
- **Новий сценарій:** файл у `config/scenarios`, аргумент `scenario:=<назва>`.

## Використані матеріали

Світ `maze.sdf`, модель Iris і міст Gazebo - ROS 2 беруться з
[ardupilot_gz](https://github.com/ArduPilot/ardupilot_gz), карта -
[slam_toolbox](https://github.com/SteveMacenski/slam_toolbox). Польоти виконуються лише в симуляції.
