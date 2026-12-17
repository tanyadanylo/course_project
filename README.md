# Автономний політ БПЛА в лабіринті — курсовий проєкт, варіант 6

Gazebo Sim Harmonic · ArduPilot SITL (DDS) · ROS 2 Humble · SLAM Toolbox · Python 3.10

Варіант 6: маршрут R06, алгоритм B (A*, діагональна евристика, 8 сусідів, w = 1,0), безпечний відступ 0,5 м, гранична швидкість 0,7 м/с, допуск 0,2 м, досліджуваний параметр — згладжування маршруту.

Точка P5 з Δx = 4,0 потрапляє в стіну лабіринту, тому до польоту її змінено на Δx = 4,7 (абсолютна точка (−4,7; −0,5)).

## Вимоги

- Ubuntu 22.04 (перевірено у WSL2 з WSLg)
- ROS 2 Humble з пакетами `slam_toolbox`, `ros_gz_bridge`, `rviz2`
- Gazebo Sim Harmonic
- ArduPilot, зібраний із DDS (`~/ardupilot`), і плагін `~/ardupilot_gazebo`
- `MicroXRCEAgent` і пакет `ardupilot_msgs` (`~/fpv_labs/install`)
- Python 3.10 з `numpy`, `matplotlib`, `pytest`, `coverage`

Шляхи до залежностей задаються змінними середовища в `scripts/setup_env.sh` (`ROS_SETUP`, `ARDUPILOT_DIR`, `ARDUPILOT_GAZEBO_DIR`, `ARDUPILOT_MSGS_SETUP`).

## Складання

```bash
git clone https://github.com/tanyadanylo/course_project.git
cd course_project
scripts/build.sh
```

## Запуск

```bash
./flight1.sh    # політ за маршрутом без додаткових перешкод
./flight2.sh    # статична перешкода до зльоту + динамічна під час польоту
```

Скрипт запускає Gazebo, ArduPilot SITL, DDS-агент, SLAM, RViz і вузли місії. Після посадки він зупиняє всі процеси й друкує журнал польоту та підсумок місії. Журнали зберігаються в `runs/`.

Окремі сценарії випробувань:

```bash
scripts/run_scenario.sh t1_check                          # T1: перевірка тем, сервісів і TF
scripts/run_scenario.sh t2_baseline                       # T2: маршрут без перешкод
scripts/run_scenario.sh t3_static                         # T3: статична перешкода
scripts/run_scenario.sh t4_dynamic                        # T4: динамічна перешкода
scripts/run_scenario.sh t2_baseline off T5_off            # T5: згладжування вимкнене
scripts/run_scenario.sh t2_baseline one_iteration T5_one_iteration
scripts/run_scenario.sh t2_baseline until_stable T5_until_stable
python3 tools/analyze_runs.py                             # таблиця й графіки результатів
```

Параметри маршруту, алгоритму, швидкості, допусків і тайм-аутів задаються в `src/drone_navigation/config/variant6.yaml`, а сценарії — в `src/drone_navigation/config/scenarios/`.

## Зупинка

`Ctrl+C` у терміналі. Якщо процеси залишились:

```bash
scripts/stop.sh
```

## Перевірка (тести)

```bash
scripts/test.sh
```

Модульні тести лежать у `src/drone_navigation/test/` і не потребують Gazebo. Звіт про покриття коду зберігається в `results/coverage.txt`.

## Архітектура

![Структурна схема системи](docs/figures/structure.png)

Код пакета `src/drone_navigation/drone_navigation/` поділено на три шари:

| Шар | Призначення |
|---|---|
| `core/` | карта, планування A*, згладжування шляху, виконання шляху, безпека, метрики, журнал (без ROS, тестується окремо) |
| `mission/` | машина станів місії: один клас-обробник на кожен стан (без ROS) |
| `ros/` | вузли ROS 2: місія, інтерфейс ArduPilot DDS, TF, керування перешкодами в Gazebo |

Алгоритм планування підключається через абстрактний клас `PathPlanner` і фабрику `create_planner()`, тому його можна замінити параметром `algorithm` без змін у логіці місії.

![Вузли та теми ROS 2](docs/figures/nodes.png)

## Джерела

- ArduPilot ROS 2 / DDS — https://ardupilot.org/dev/docs/ros2.html
- ardupilot_gazebo — https://github.com/ArduPilot/ardupilot_gazebo
- SLAM Toolbox — https://github.com/SteveMacenski/slam_toolbox
- Gazebo Sim — https://gazebosim.org/docs/harmonic
- Світ `iris_maze_lab2.sdf` і структура вузла з обробниками станів — з лабораторної роботи №2.
