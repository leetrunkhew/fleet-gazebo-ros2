# Fleet Workspace Rules (`fleet_ws`)

## Tech Stack
- **OS & Middleware**: Ubuntu 24.04, ROS 2 Jazzy (`/opt/ros/jazzy`), Gazebo Harmonic (`gz sim`).
- **Package**: `fleet_gazebo` (`ament_python`), Python 3.12.
- **Dependencies**: `rclpy`, `geometry_msgs`, `nav_msgs`, `sensor_msgs`, `std_msgs`, `numpy`, `scipy`, `matplotlib`, `pyyaml`.

## Build & Run Commands
- Always source ROS 2 before building:
  `source /opt/ros/jazzy/setup.bash && colcon build --symlink-install --packages-select fleet_gazebo`
- Source the workspace overlay before running nodes:
  `source install/setup.bash`
- Launch simulation:
  `ros2 launch fleet_gazebo multi_robot.launch.py algorithm:=distance_cost task_mode:=benchmark`
- Run benchmark & plots:
  `ros2 run fleet_gazebo run_benchmark && ros2 run fleet_gazebo plot_results`

## Safety & Hygiene Rules
- **Never edit** generated files inside `build/`, `install/`, or `log/`.
- **Never commit** `build/`, `install/`, `log/`, `__pycache__/`, or temporary Office/LibreOffice lock files (`.~lock.*#`).
- Preserve existing simulation parameters, Gazebo SDF models (`models/`, `worlds/`), and benchmark scenario matrices (`config/scenarios.yaml`) unless explicitly asked to modify them.

## Architecture Map
- `src/fleet_gazebo/launch/multi_robot.launch.py`: Launches Gazebo Harmonic, spawns `robot1`–`robot4`, bridges topics via `ros_gz_bridge`, and starts navigation + task manager nodes.
- `src/fleet_gazebo/fleet_gazebo/obstacle_avoidance.py`: Local VFH+ autonomous navigator.
- `src/fleet_gazebo/fleet_gazebo/task_manager.py`: Centralized MRTA dispatcher (`fifo`, `greedy`, `distance_cost` Hungarian) with FSM and Watchdog FDIR reclamation.
- `src/fleet_gazebo/fleet_gazebo/fault_injector.py`: Fault injection node (`scenario`, `timed`, `manual` modes) reading `src/fleet_gazebo/config/scenarios.yaml`.
- `src/fleet_gazebo/fleet_gazebo/run_benchmark.py`: Runs 13 scenarios × 2 algorithms × 3 seeds (78 trials) and outputs `reports/experiments_results.csv` + `reports/benchmark_summary.json`.
- `src/fleet_gazebo/fleet_gazebo/plot_results.py`: Generates 5 300-DPI KPI figures in `reports/figures/`.

## Cross-OS & Code Quality Notes
- `run_benchmark.py` and `plot_results.py` currently set `ws_dir = '/home/letrunghieu/fleet_ws'`; keep this in mind if refactoring for cross-platform portability.
- Maintain compatibility with `ament_flake8` and `ament_pep257` style checks in `src/fleet_gazebo/test/`.
