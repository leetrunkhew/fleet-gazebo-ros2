---
name: ros2-benchmark
description: >-
  Builds the fleet_gazebo ROS 2 package, runs the 78-trial MRTA fault-scenario
  benchmark, regenerates KPI plots, and validates output CSV/JSON/PNG artifacts.
  Use when asked to build fleet_gazebo, run benchmarks, update KPI figures, or
  verify benchmark outputs.
---

# ROS 2 Fleet Benchmark & Plot Runbook

Follow these steps in order from `/home/letrunghieu/fleet_ws`:

## 1. Build the ROS 2 Package
```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select fleet_gazebo
source install/setup.bash
```
Verify that `colcon build` exits with code `0` and reports `1 package finished`.

## 2. Run the 78-Trial Benchmark
```bash
ros2 run fleet_gazebo run_benchmark
```
This runs 13 scenarios (1 baseline + 12 fault scenarios from `src/fleet_gazebo/config/scenarios.yaml`) × 2 algorithms (`greedy`, `distance_cost`) × 3 seeds (`101`, `202`, `303`).

## 3. Validate Benchmark Outputs
Verify that both output files exist and are valid:
- `reports/experiments_results.csv` has **79 lines** (1 header + 78 result rows).
- `reports/benchmark_summary.json` is valid JSON containing **13 scenario keys**.

Quick validation command:
```bash
wc -l reports/experiments_results.csv && python3 -c "import json; d=json.load(open('reports/benchmark_summary.json')); print('Scenarios:', len(d))"
```

## 4. Generate KPI Figures
```bash
ros2 run fleet_gazebo plot_results
```

## 5. Verify Generated Figures
Confirm that all 5 KPI PNG files in `reports/figures/` exist and are non-empty:
- `reports/figures/kpi1_makespan_comparison.png`
- `reports/figures/kpi2_distance_comparison.png`
- `reports/figures/kpi3_workload_balance.png`
- `reports/figures/kpi4_reallocation_latency.png`
- `reports/figures/kpi5_radar_overall_performance.png`
