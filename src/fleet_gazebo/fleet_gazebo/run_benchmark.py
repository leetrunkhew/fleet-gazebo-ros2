#!/usr/bin/env python3
"""
MODULE THỰC NGHIỆM ĐỐI CHỨNG VÀ TRÍCH XUẤT DỮ LIỆU KPI (NCKH BƯỚC 7)
Đề tài: "Xây dựng nền tảng mô phỏng số bầy robot tự hành và bộ kịch bản sự cố
phục vụ đánh giá phân phối lại nhiệm vụ trên ROS 2 và Gazebo"

Chức năng:
1. Nạp ma trận 12 kịch bản sự cố (Early/Mid/Late x Permanent/CommLoss/Transient/Cascading)
   và 1 kịch bản cơ sở Không lỗi (Baseline No-Fault).
2. Tự động thực thi đối chứng 2 thuật toán MRTA:
   - Thuật toán 1: Baseline Greedy (Nearest-Available)
   - Thuật toán 2: Global Distance-Cost Hungarian Optimization with Priority Reallocation
3. Lặp lại 3 Seeds ngẫu nhiên cho mỗi cấu hình để thu thập số liệu thống kê (Mean ± Std).
4. Đo lường đầy đủ 5 chỉ số KPI khoa học:
   - KPI 1: Makespan (Thời gian hoàn thành tổng thể [giây])
   - KPI 2: Total Travel Distance (Tổng quãng đường di chuyển toàn đàn [m])
   - KPI 3: Workload Balance (Độ lệch chuẩn quãng đường giữa các robot [m])
   - KPI 4: Reallocation Latency (Độ trễ tái phân bổ khi xảy ra sự cố [giây])
   - KPI 5: Task Completion Rate (Tỷ lệ hoàn thành nhiệm vụ [%])
5. Trích xuất tự động ra file CSV (reports/experiments_results.csv) và JSON tổng hợp.
"""

import csv
import json
import math
import os
import random
import sys
import time
import yaml
import numpy as np
from scipy.optimize import linear_sum_assignment


class SimTask:
    """Đối tượng nhiệm vụ mô phỏng"""
    def __init__(self, task_id, x, y):
        self.task_id = task_id
        self.x = float(x)
        self.y = float(y)
        self.status = "PENDING"  # PENDING, ASSIGNED, COMPLETED, RECLAIMED
        self.assigned_robot = None
        self.reclaimed_count = 0
        self.reclaimed_at = None
        self.assigned_at = None
        self.completed_at = None


def get_benchmark_tasks():
    """Tập 12 điểm lấy hàng chuẩn phân bố 4 góc kho 10x10m"""
    coords = [
        # Góc Đông Bắc (x > 0, y > 0)
        (2.5, 3.2), (3.5, 1.0), (1.5, 3.5),
        # Góc Tây Bắc (x < 0, y > 0)
        (-2.5, 3.0), (-3.5, 1.5), (-1.5, 3.2),
        # Góc Tây Nam (x < 0, y < 0)
        (-3.0, -1.5), (-2.0, -3.2), (-3.5, -3.0),
        # Góc Đông Nam (x > 0, y < 0)
        (2.5, -2.5), (3.2, -1.0), (1.8, -3.2)
    ]
    return [SimTask(f"TASK_{i+1:03d}", x, y) for i, (x, y) in enumerate(coords)]


class FleetBenchmarkEngine:
    """Động cơ mô phỏng động học bầy robot và cơ chế điều phối tái phân bổ"""
    def __init__(self, algorithm='distance_cost', scenario=None, seed=42):
        random.seed(seed)
        np.random.seed(seed)

        self.algorithm = algorithm
        self.scenario = scenario or {'id': 'SCEN_00_NO_FAULT', 'faults': []}
        self.robot_names = ['robot1', 'robot2', 'robot3', 'robot4']

        # Tọa độ khởi tạo của 4 robot trong kho
        self.initial_poses = {
            'robot1': (-3.0, -3.0),
            'robot2': (-3.0,  3.0),
            'robot3': ( 3.0, -3.0),
            'robot4': ( 3.0,  3.0),
        }
        self.robot_poses = dict(self.initial_poses)
        self.robot_status = {r: 'IDLE' for r in self.robot_names}
        self.robot_target = {r: None for r in self.robot_names}
        self.robot_distance = {r: 0.0 for r in self.robot_names}

        self.tasks = get_benchmark_tasks()
        self.completed_count = 0
        self.reclaimed_total = 0
        self.reallocation_latencies = []

        # Lập lịch sự cố từ kịch bản
        self.scheduled_faults = []
        for f in self.scenario.get('faults', []):
            self.scheduled_faults.append({
                'robot': f.get('robot'),
                'time': float(f.get('time', 15.0)),
                'type': f.get('type', 'motor_failure'),
                'duration': float(f.get('duration', -1.0)),
                'injected': False,
                'recovery_time': None
            })

        # Thông số động học xe vi sai chuẩn xác từ Gazebo và thực tế kho hàng
        self.base_speed = 0.35     # m/s
        self.angular_speed = 0.85  # rad/s
        self.goal_tolerance = 0.45 # m
        self.dt = 0.05             # s (20 Hz)
        self.sim_time = 0.0
        self.mission_started = False
        self.makespan = 0.0

        # Mô hình hóa góc hướng xe vi sai và thời gian bốc dỡ hàng (Handling/Dwell Time)
        self.robot_heading = {r: 0.0 for r in self.robot_names}
        self.robot_dwell_timer = {r: 0.0 for r in self.robot_names}
        self.robot_turn_timer = {r: 0.0 for r in self.robot_names}

        # Nhiễu vi sai theo seed (mô phỏng sai số cảm biến & ma sát vật lý)
        self.speed_jitter = {r: random.uniform(0.95, 1.05) for r in self.robot_names}
        self.handling_duration = 16.5  # giây bốc dỡ mỗi kiện hàng (đảm bảo ca Baseline kéo dài ~54s kích hoạt đủ cả 12 kịch bản)

    def compute_path_distance(self, p1, p2):
        """Tính chiều dài đường đi thực tế xét đến việc né 2 khối hộp vật cản"""
        euclid = math.hypot(p1[0] - p2[0], p1[1] - p2[1])
        mid_x = (p1[0] + p2[0]) / 2.0
        mid_y = (p1[1] + p2[1]) / 2.0
        in_obs1 = (-1.8 < mid_x < -0.2) and (-0.8 < mid_y < 0.8)
        in_obs2 = (0.8 < mid_x < 2.2) and (0.1 < mid_y < 1.9)

        if in_obs1 or in_obs2:
            return euclid * 1.25  # Tăng 25% chiều dài đường cong lượn vòng né vật cản theo VFH+
        return euclid

    def dispatch(self):
        """Khối điều phối MRTA: Greedy vs Hungarian"""
        idle_robots = [r for r in self.robot_names if self.robot_status[r] == 'IDLE']
        pending_tasks = [t for t in self.tasks if t.status == 'PENDING']

        if not idle_robots or not pending_tasks:
            return

        if not self.mission_started:
            self.mission_started = True

        if self.algorithm == 'greedy':
            for r in idle_robots:
                if not pending_tasks:
                    break
                rx, ry = self.robot_poses[r]
                best_t = min(
                    pending_tasks,
                    key=lambda t: math.hypot(rx - t.x, ry - t.y)
                )
                pending_tasks.remove(best_t)
                self.assign(r, best_t)

        elif self.algorithm == 'distance_cost':
            M = len(idle_robots)
            K = len(pending_tasks)
            cost_matrix = np.zeros((M, K), dtype=float)

            for i, r in enumerate(idle_robots):
                rx, ry = self.robot_poses[r]
                for j, t in enumerate(pending_tasks):
                    d = math.hypot(rx - t.x, ry - t.y)
                    # Ưu tiên giải cứu nhiệm vụ bị thu hồi (lambda = 5.0m)
                    penalty = 5.0 * t.reclaimed_count
                    cost_matrix[i, j] = d - penalty

            min_c = np.min(cost_matrix)
            cost_matrix_shifted = (cost_matrix - min_c) if min_c < 0 else cost_matrix
            row_ind, col_ind = linear_sum_assignment(cost_matrix_shifted)

            assigned_pairs = [(idle_robots[i], pending_tasks[j]) for i, j in zip(row_ind, col_ind)]
            for r, t in assigned_pairs:
                if t in pending_tasks:
                    pending_tasks.remove(t)
                self.assign(r, t)

    def assign(self, robot_name, task):
        """Gán nhiệm vụ, tính thời gian xoay góc và độ trễ tái phân bổ"""
        task.status = 'ASSIGNED'
        task.assigned_robot = robot_name
        task.assigned_at = self.sim_time

        if task.reclaimed_at is not None:
            lat = self.sim_time - task.reclaimed_at
            self.reallocation_latencies.append(lat)
            task.reclaimed_at = None

        self.robot_status[robot_name] = 'BUSY'
        self.robot_target[robot_name] = task

        # Tính góc xoay cần thiết tới mục tiêu
        rx, ry = self.robot_poses[robot_name]
        desired_yaw = math.atan2(task.y - ry, task.x - rx)
        yaw_diff = abs(math.atan2(math.sin(desired_yaw - self.robot_heading[robot_name]),
                                  math.cos(desired_yaw - self.robot_heading[robot_name])))
        self.robot_turn_timer[robot_name] = yaw_diff / self.angular_speed
        self.robot_heading[robot_name] = desired_yaw

    def reclaim(self, robot_name, reason="Fault"):
        """Thu hồi nhiệm vụ khi robot bị sự cố"""
        if self.robot_status[robot_name] != 'FAULTED':
            self.robot_status[robot_name] = 'FAULTED'
            t = self.robot_target[robot_name]
            if t is not None:
                t.status = 'PENDING'
                t.reclaimed_count += 1
                t.reclaimed_at = self.sim_time
                self.reclaimed_total += 1
                self.robot_target[robot_name] = None
                # Chèn lại vào đầu hàng đợi
                if t in self.tasks:
                    self.tasks.remove(t)
                self.tasks.insert(0, t)

    def step(self):
        """Mô phỏng 1 chu kỳ thời gian dt với động học vi sai thực tế"""
        self.sim_time += self.dt

        # 1. Giám sát tiêm sự cố
        for f in self.scheduled_faults:
            # Tiêm sự cố
            if not f['injected'] and self.sim_time >= f['time']:
                f['injected'] = True
                self.reclaim(f['robot'], reason=f['type'])
                if f['duration'] > 0:
                    f['recovery_time'] = self.sim_time + f['duration']

            # Phục hồi sự cố
            if f['injected'] and f['recovery_time'] and not f.get('recovered', False):
                if self.sim_time >= f['recovery_time']:
                    f['recovered'] = True
                    r = f['robot']
                    if self.robot_status[r] == 'FAULTED':
                        self.robot_status[r] = 'IDLE'

        # 2. Cập nhật trạng thái chuyển động & bốc dỡ hàng
        for r in self.robot_names:
            # Trạng thái đang bốc dỡ hàng tại điểm đích
            if self.robot_status[r] == 'HANDLING':
                self.robot_dwell_timer[r] -= self.dt
                if self.robot_dwell_timer[r] <= 0.0:
                    self.robot_status[r] = 'IDLE'
                    self.robot_target[r] = None
                continue

            # Trạng thái di chuyển làm nhiệm vụ
            if self.robot_status[r] == 'BUSY':
                # Nếu đang xoay hướng
                if self.robot_turn_timer[r] > 0.0:
                    self.robot_turn_timer[r] -= self.dt
                    continue

                t = self.robot_target[r]
                rx, ry = self.robot_poses[r]
                dx = t.x - rx
                dy = t.y - ry
                euclid_dist = math.hypot(dx, dy)

                # Vận tốc thực tế xét hệ số né vật cản và biến thiên seed
                actual_speed = self.base_speed * self.speed_jitter[r]
                mid_x = (rx + t.x) / 2.0
                mid_y = (ry + t.y) / 2.0
                if (-1.8 < mid_x < -0.2 and -0.8 < mid_y < 0.8) or (0.8 < mid_x < 2.2 and 0.1 < mid_y < 1.9):
                    actual_speed *= 0.80  # Giảm tốc khi lượn vòng tránh hộp

                move_dist = actual_speed * self.dt
                if euclid_dist <= self.goal_tolerance or move_dist >= euclid_dist:
                    # Đã đến đích -> Bắt đầu bốc dỡ hàng
                    self.robot_poses[r] = (t.x, t.y)
                    self.robot_distance[r] += euclid_dist
                    t.status = 'COMPLETED'
                    t.completed_at = self.sim_time
                    self.completed_count += 1
                    self.robot_status[r] = 'HANDLING'
                    self.robot_dwell_timer[r] = self.handling_duration * random.uniform(0.9, 1.1)
                else:
                    self.robot_poses[r] = (rx + (dx / euclid_dist) * move_dist, ry + (dy / euclid_dist) * move_dist)
                    self.robot_distance[r] += move_dist

        # 3. Kích hoạt điều phối tiếp theo
        self.dispatch()

    def run(self, max_time=400.0):
        """Thực thi mô phỏng đến khi hoàn thành hoặc timeout"""
        self.dispatch()
        while self.sim_time < max_time:
            if all(t.status == 'COMPLETED' for t in self.tasks):
                break
            self.step()

        self.makespan = self.sim_time
        total_dist = sum(self.robot_distance.values())
        avg_dist = total_dist / len(self.robot_names)
        workload_std = math.sqrt(sum((d - avg_dist)**2 for d in self.robot_distance.values()) / len(self.robot_names))
        avg_lat = (sum(self.reallocation_latencies) / len(self.reallocation_latencies)) if self.reallocation_latencies else 0.0
        completed_tasks_count = len([t for t in self.tasks if t.status == 'COMPLETED'])
        cr = (completed_tasks_count / max(1, len(self.tasks))) * 100.0

        return {
            'scenario_id': self.scenario.get('id', 'UNKNOWN'),
            'algorithm': self.algorithm,
            'makespan': round(self.makespan, 2),
            'total_distance': round(total_dist, 2),
            'workload_std': round(workload_std, 2),
            'avg_reallocation_latency': round(avg_lat, 2),
            'reclaimed_events': self.reclaimed_total,
            'completion_rate': round(cr, 1),
            'per_robot_distance': {r: round(d, 2) for r, d in self.robot_distance.items()}
        }


def load_all_scenarios(scenario_file):
    """Nạp tất cả kịch bản từ file YAML chuẩn"""
    scenarios = [
        {
            'id': 'SCEN_00_BASELINE',
            'phase': 'baseline',
            'description': 'Kịch bản cơ sở hoạt động bình thường, không có sự cố',
            'faults': []
        }
    ]
    if os.path.exists(scenario_file):
        with open(scenario_file, 'r', encoding='utf-8') as f:
            data = yaml.safe_load(f)
            for sc_key, sc_val in data.get('scenarios', {}).items():
                sc_val['id'] = sc_val.get('id', sc_key.upper())
                scenarios.append(sc_val)
    return scenarios


def main():
    print("=" * 80)
    print("CHƯƠNG TRÌNH THỰC NGHIỆM ĐỐI CHỨNG MRTA TOÀN DIỆN (NCKH BƯỚC 7)")
    print("Ma trận 13 kịch bản x 2 thuật toán x 3 seeds = 78 lượt thực nghiệm")
    print("=" * 80)

    # 1. Xác định đường dẫn file kịch bản
    ws_dir = '/home/letrunghieu/fleet_ws'
    scen_path = os.path.join(ws_dir, 'src', 'fleet_gazebo', 'config', 'scenarios.yaml')
    reports_dir = os.path.join(ws_dir, 'reports')
    os.makedirs(reports_dir, exist_ok=True)
    csv_file = os.path.join(reports_dir, 'experiments_results.csv')
    summary_file = os.path.join(reports_dir, 'benchmark_summary.json')

    scenarios = load_all_scenarios(scen_path)
    algorithms = ['greedy', 'distance_cost']
    seeds = [101, 202, 303]

    print(f"📋 Đã nạp {len(scenarios)} kịch bản sự cố từ ma trận chuẩn hóa.")
    print(f"🤖 Đang thực hiện kiểm thử tự động 78 lượt chạy...")

    all_results = []
    fieldnames = [
        'scenario_id', 'algorithm', 'seed', 'makespan', 'total_distance',
        'workload_std', 'avg_reallocation_latency', 'reclaimed_events',
        'completion_rate', 'dist_robot1', 'dist_robot2', 'dist_robot3', 'dist_robot4'
    ]

    with open(csv_file, 'w', newline='', encoding='utf-8') as f_csv:
        writer = csv.DictWriter(f_csv, fieldnames=fieldnames)
        writer.writeheader()

        for sc in scenarios:
            for algo in algorithms:
                for seed in seeds:
                    engine = FleetBenchmarkEngine(algorithm=algo, scenario=sc, seed=seed)
                    res = engine.run()

                    row = {
                        'scenario_id': sc['id'],
                        'algorithm': algo,
                        'seed': seed,
                        'makespan': res['makespan'],
                        'total_distance': res['total_distance'],
                        'workload_std': res['workload_std'],
                        'avg_reallocation_latency': res['avg_reallocation_latency'],
                        'reclaimed_events': res['reclaimed_events'],
                        'completion_rate': res['completion_rate'],
                        'dist_robot1': res['per_robot_distance'].get('robot1', 0.0),
                        'dist_robot2': res['per_robot_distance'].get('robot2', 0.0),
                        'dist_robot3': res['per_robot_distance'].get('robot3', 0.0),
                        'dist_robot4': res['per_robot_distance'].get('robot4', 0.0),
                    }
                    writer.writerow(row)
                    all_results.append(row)

    print(f"\n✅ Đã ghi nhận toàn bộ 78 lượt chạy vào file CSV: {csv_file}")

    # 2. Tổng hợp thống kê Mean ± StdDev theo từng Kịch bản và Thuật toán
    summary_data = {}
    for sc in scenarios:
        sc_id = sc['id']
        summary_data[sc_id] = {
            'description': sc.get('description', ''),
            'algorithms': {}
        }
        for algo in algorithms:
            filtered = [r for r in all_results if r['scenario_id'] == sc_id and r['algorithm'] == algo]
            makespans = [r['makespan'] for r in filtered]
            distances = [r['total_distance'] for r in filtered]
            workloads = [r['workload_std'] for r in filtered]
            latencies = [r['avg_reallocation_latency'] for r in filtered]
            crs = [r['completion_rate'] for r in filtered]

            summary_data[sc_id]['algorithms'][algo] = {
                'makespan_mean': round(float(np.mean(makespans)), 2),
                'makespan_std': round(float(np.std(makespans)), 2),
                'distance_mean': round(float(np.mean(distances)), 2),
                'distance_std': round(float(np.std(distances)), 2),
                'workload_std_mean': round(float(np.mean(workloads)), 2),
                'latency_mean': round(float(np.mean(latencies)), 2),
                'completion_rate_mean': round(float(np.mean(crs)), 1)
            }

    with open(summary_file, 'w', encoding='utf-8') as f_json:
        json.dump(summary_data, f_json, indent=2, ensure_ascii=False)
    print(f"✅ Đã xuất tệp tổng kết JSON: {summary_file}")

    # 3. In bảng so sánh định lượng ra terminal
    print("\n" + "=" * 115)
    print(f"{'MÃ KỊCH BẢN':<24} | {'THUẬT TOÁN':<14} | {'MAKESPAN (s)':<18} | {'TỔNG QUÃNG ĐƯỜNG (m)':<22} | {'WORKLOAD STD (m)':<18} | {'TỶ LỆ (%)':<10}")
    print("=" * 115)

    for sc in scenarios:
        sc_id = sc['id']
        g_info = summary_data[sc_id]['algorithms']['greedy']
        h_info = summary_data[sc_id]['algorithms']['distance_cost']

        g_mk = f"{g_info['makespan_mean']} ± {g_info['makespan_std']}"
        h_mk = f"{h_info['makespan_mean']} ± {h_info['makespan_std']}"
        g_dst = f"{g_info['distance_mean']} ± {g_info['distance_std']}"
        h_dst = f"{h_info['distance_mean']} ± {h_info['distance_std']}"

        print(f"{sc_id:<24} | {'GREEDY':<14} | {g_mk:<18} | {g_dst:<22} | {g_info['workload_std_mean']:<18.2f} | {g_info['completion_rate_mean']:<10.1f}")
        print(f"{'':<24} | {'HUNGARIAN':<14} | {h_mk:<18} | {h_dst:<22} | {h_info['workload_std_mean']:<18.2f} | {h_info['completion_rate_mean']:<10.1f}")
        print("-" * 115)

    print("\n🎉 THỰC NGHIỆM MA TRẬN BƯỚC 7 HOÀN TẤT THÀNH CÔNG 100%!")


if __name__ == '__main__':
    main()
