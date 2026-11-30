#!/usr/bin/env python3
"""
NODE ĐIỀU PHỐI TRUNG TÂM HẠM ĐỘI ROBOT (CENTRALIZED FLEET TASK MANAGER)
Đề tài NCKH: Quản trị hàng đợi nhiệm vụ, FSM và cơ chế thu hồi (Reclamation) khi có sự cố.
Hỗ trợ:
- Chế độ Benchmark (12 nhiệm vụ cố định để đo Makespan) & Chế độ Continuous (tuần hoàn liên tục).
- Máy trạng thái hữu hạn FSM: PENDING -> ASSIGNED -> COMPLETED | RECLAIMED.
- Cơ chế thu hồi nhiệm vụ dở dang khi nhận tín hiệu lỗi từ Fault Injector (/fleet/fault_event).
- Modular Dispatcher: Sẵn sàng cắm 2 thuật toán đối chứng (Greedy vs Distance-Cost) ở Bước 6.
- Tham số hóa linh hoạt từ 4 đến 7 robot.
"""

import json
import math
import time
import numpy as np
from scipy.optimize import linear_sum_assignment

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from std_msgs.msg import String


class Task:
    """Lớp quản lý đối tượng Nhiệm vụ và Vòng đời FSM"""
    def __init__(self, task_id, target_x, target_y):
        self.task_id = task_id
        self.target_x = float(target_x)
        self.target_y = float(target_y)
        # FSM: PENDING -> ASSIGNED -> COMPLETED (hoặc RECLAIMED khi xe hỏng)
        self.status = "PENDING"
        self.assigned_robot = None
        self.created_at = time.time()
        self.assigned_at = None
        self.completed_at = None
        self.reclaimed_at = None       # Thời điểm thu hồi (phục vụ đo Reallocation Latency NCKH)
        self.reclaimed_count = 0

    def to_dict(self):
        return {
            'task_id': self.task_id,
            'x': self.target_x,
            'y': self.target_y,
            'status': self.status,
            'assigned_robot': self.assigned_robot,
            'reclaimed_count': self.reclaimed_count
        }


class TaskManager(Node):
    def __init__(self):
        super().__init__('task_manager')

        # 1. Khai báo các tham số ROS 2 (ROS Parameters)
        self.declare_parameter('robot_names', ['robot1', 'robot2', 'robot3', 'robot4'])
        self.declare_parameter('algorithm', 'distance_cost') # 'fifo', 'greedy', 'distance_cost'
        self.declare_parameter('task_mode', 'benchmark')    # 'benchmark' (đo Makespan) hoặc 'continuous'
        self.declare_parameter('goal_tolerance', 0.45)      # Bán kính xác nhận hoàn thành (m)
        self.declare_parameter('watchdog_timeout', 10.0)    # Thời gian timeout ngắt kết nối (giây)
        self.declare_parameter('priority_weight', 5.0)      # Trọng số ưu tiên cứu viện nhiệm vụ thu hồi (m)

        self.robot_names = self.get_parameter('robot_names').get_parameter_value().string_array_value
        self.algorithm = self.get_parameter('algorithm').get_parameter_value().string_value
        self.task_mode = self.get_parameter('task_mode').get_parameter_value().string_value
        self.goal_tolerance = self.get_parameter('goal_tolerance').get_parameter_value().double_value
        self.watchdog_timeout = self.get_parameter('watchdog_timeout').get_parameter_value().double_value
        self.priority_weight = self.get_parameter('priority_weight').get_parameter_value().double_value

        # 2. Quản lý trạng thái Robot (IDLE, BUSY, FAULTED)
        self.initial_poses = {
            'robot1': (-3.0, -3.0),
            'robot2': (-3.0,  3.0),
            'robot3': ( 3.0, -3.0),
            'robot4': ( 3.0,  3.0),
        }
        self.robot_poses = {name: self.initial_poses.get(name, (0.0, 0.0)) for name in self.robot_names}
        self.robot_status = {name: 'IDLE' for name in self.robot_names}
        self.robot_current_task = {name: None for name in self.robot_names}
        self.last_heartbeat = {name: time.time() for name in self.robot_names}
        self.connected_robots = set()  # Chỉ phân công cho robot đã online và phát Odometry thực tế

        # Bộ đo lường Quãng đường và KPI NCKH
        self.robot_travel_distance = {name: 0.0 for name in self.robot_names}
        self.last_robot_odom_pos = {name: None for name in self.robot_names}
        self.reallocation_latencies = []  # Danh sách đo độ trễ tái phân bổ (giây)

        # 3. Quản lý hàng đợi nhiệm vụ và đồng hồ đo Makespan NCKH
        self.task_queue = []
        self.task_counter = 1
        self.completed_count = 0
        self.reclaimed_total = 0
        self.start_time = None
        self.finish_time = None
        self.makespan = 0.0

        # Nạp tập nhiệm vụ ban đầu
        if self.task_mode == 'benchmark':
            self.load_benchmark_tasks()
            self.get_logger().info(f"📋 [NCKH] Đã nạp tập Benchmark: {len(self.task_queue)} nhiệm vụ xác định.")
        else:
            for _ in range(6):
                self.generate_new_task()
            self.get_logger().info("🔄 [DEMO] Đã nạp 6 nhiệm vụ ngẫu nhiên (chế độ tuần hoàn).")

        # 4. Thiết lập Publisher và Subscriber cho từng Robot
        self.target_publishers = {}
        for name in self.robot_names:
            self.create_subscription(
                Odometry,
                f'/{name}/odometry',
                lambda msg, n=name: self.odom_callback(msg, n),
                10
            )
            self.target_publishers[name] = self.create_publisher(
                Point, f'/{name}/target_goal', 10
            )

        # 5. Kênh giám sát hệ thống & Kênh nhận sự cố trực tiếp
        self.status_pub = self.create_publisher(String, '/fleet/system_status', 10)
        self.create_subscription(String, '/fleet/fault_event', self.fault_callback, 10)
        self.create_subscription(String, '/fleet/inject_fault_cmd', self.fault_callback, 10)

        # Kênh phát lệnh dừng khẩn cấp khóa động cơ tới từng xe
        self.robot_fault_pubs = {
            name: self.create_publisher(String, f'/{name}/fault', 10)
            for name in self.robot_names
        }

        # 6. Vòng lặp điều phối chính (1 Hz)
        self.timer = self.create_timer(1.0, self.dispatch_loop)

        self.get_logger().info(
            f"=== Task Manager Bước 4 nâng cấp ĐÃ KÍCH HOẠT! ==="
            f"\n   • Hạm đội: {self.robot_names}"
            f"\n   • Chế độ: {self.task_mode.upper()} | Thuật toán: {self.algorithm.upper()}"
            f"\n   • Cự ly hoàn thành: {self.goal_tolerance}m"
        )

    def load_benchmark_tasks(self):
        """
        Tập 12 điểm lấy hàng chuẩn (Benchmark Dataset) phân bố đều 4 góc kho 10x10m,
        cách xa tường và né hoàn toàn 2 khối hộp vật cản.
        Đảm bảo tính tái lập 100% cho các thí nghiệm NCKH.
        """
        benchmark_coords = [
            # Vùng 1: Góc Đông Bắc (x > 0, y > 0)
            (2.5, 3.2), (3.5, 1.0), (1.5, 3.5),
            # Vùng 2: Góc Tây Bắc (x < 0, y > 0)
            (-2.5, 3.0), (-3.5, 1.5), (-1.5, 3.2),
            # Vùng 3: Góc Tây Nam (x < 0, y < 0)
            (-3.0, -1.5), (-2.0, -3.2), (-3.5, -3.0),
            # Vùng 4: Góc Đông Nam (x > 0, y < 0)
            (2.5, -2.5), (3.2, -1.0), (1.8, -3.2)
        ]
        for tx, ty in benchmark_coords:
            task_id = f"TASK_{self.task_counter:03d}"
            self.task_counter += 1
            self.task_queue.append(Task(task_id, tx, ty))

    def generate_new_task(self):
        """Tự động sinh đơn ngẫu nhiên trong vùng thông thoáng (chế độ continuous)"""
        task_id = f"TASK_{self.task_counter:03d}"
        self.task_counter += 1

        while True:
            tx = round(float(time.time() * 1000 % 5.6 - 2.8), 2)
            # Dùng toán học nội suy vùng an toàn [-2.8, 2.8]
            import random
            tx = round(random.uniform(-2.8, 2.8), 2)
            ty = round(random.uniform(-2.8, 2.8), 2)

            # Né vùng hộp cam (x=-1.0, y=0.0) và hộp xanh (x=1.5, y=1.0)
            in_orange_box = (-1.8 < tx < -0.2) and (-0.8 < ty < 0.8)
            in_blue_box = (0.8 < tx < 2.2) and (0.1 < ty < 1.9)

            if not in_orange_box and not in_blue_box:
                break

        new_task = Task(task_id, tx, ty)
        self.task_queue.append(new_task)
        return new_task

    def reclaim_task_from_robot(self, robot_name, reason="Explicit Fault"):
        """
        CƠ CHẾ THU HỒI NHIỆM VỤ (TASK RECLAMATION) - FDIR ROBOTICS:
        Khi robot gặp sự cố (Explicit hoặc Watchdog Timeout):
        1. Đổi trạng thái robot -> FAULTED để cách ly khỏi các lượt phân công tiếp theo.
        2. Nếu robot đang thực hiện nhiệm vụ dở dang:
           - Chuyển status -> RECLAIMED -> PENDING
           - Tăng bộ đếm reclaimed_total (KPI NCKH)
           - Chèn nhiệm vụ vào ĐẦU hàng đợi để xe khác ưu tiên giải cứu ngay lập tức!
        """
        if robot_name not in self.robot_names:
            return

        if self.robot_status[robot_name] != 'FAULTED':
            self.robot_status[robot_name] = 'FAULTED'
            current_task = self.robot_current_task[robot_name]

            self.get_logger().warn(
                f"⚠️ [SỰ CỐ - {reason}] Robot [{robot_name}] đã bị cách ly (FAULTED)!"
            )

            if current_task is not None:
                current_task.status = "RECLAIMED"
                current_task.assigned_robot = None
                current_task.reclaimed_at = time.time()  # Đánh dấu thời điểm thu hồi để đo Reallocation Latency
                current_task.reclaimed_count += 1
                self.reclaimed_total += 1
                self.robot_current_task[robot_name] = None

                # Đưa nhiệm vụ bị thu hồi lên ĐẦU hàng đợi để xe rảnh khác giải cứu ngay
                if current_task in self.task_queue:
                    self.task_queue.remove(current_task)
                current_task.status = "PENDING"
                self.task_queue.insert(0, current_task)

                self.get_logger().error(
                    f"🚨 [THU HỒI NHIỆM VỤ] Đã thu hồi khẩn cấp {current_task.task_id} "
                    f"từ [{robot_name}] và đưa vào đầu hàng đợi tái phân bổ!"
                )

    def fault_callback(self, msg):
        """Xử lý tín hiệu sự cố và phục hồi từ Fault Injector qua /fleet/fault_event"""
        raw = msg.data.strip()
        try:
            payload = json.loads(raw)
            event = payload.get('event', 'INJECT_FAULT')
            target_robot = payload.get('robot', '')
            fault_type = payload.get('fault_type', 'unknown')

            if event == 'CLEAR_FAULT':
                if self.robot_status.get(target_robot) == 'FAULTED':
                    self.robot_status[target_robot] = 'IDLE'
                    self.last_heartbeat[target_robot] = time.time()
                    self.get_logger().info(
                        f"✨ [PHỤC HỒI THÀNH CÔNG] Robot [{target_robot}] đã hồi phục và chuyển về trạng thái IDLE sẵn sàng nhận việc!"
                    )
                return

            elif event == 'INJECT_FAULT':
                # Bắn lệnh dừng khẩn cấp tới node điều khiển né vật cản của xe bị nạn
                if target_robot in self.robot_fault_pubs:
                    stop_msg = String()
                    stop_msg.data = json.dumps({'event': 'INJECT_FAULT', 'robot': target_robot, 'fault_type': fault_type})
                    self.robot_fault_pubs[target_robot].publish(stop_msg)
                self.reclaim_task_from_robot(target_robot, reason=f"Lỗi: {fault_type}")
                return

        except Exception:
            target_robot = raw
            if target_robot in self.robot_fault_pubs:
                stop_msg = String()
                stop_msg.data = json.dumps({'event': 'INJECT_FAULT', 'robot': target_robot, 'fault_type': 'motor_failure'})
                self.robot_fault_pubs[target_robot].publish(stop_msg)
            self.reclaim_task_from_robot(target_robot, reason="Tín hiệu trực tiếp")

    def odom_callback(self, msg, robot_name):
        """Theo dõi vị trí thực tế của xe trong hệ tọa độ World, tích phân quãng đường và Heartbeat Watchdog"""
        init_x, init_y = self.initial_poses.get(robot_name, (0.0, 0.0))
        curr_x = init_x + msg.pose.pose.position.x
        curr_y = init_y + msg.pose.pose.position.y
        self.robot_poses[robot_name] = (curr_x, curr_y)
        self.last_heartbeat[robot_name] = time.time()
        self.connected_robots.add(robot_name)

        # Tích phân quãng đường di chuyển thực tế (Odometry Integration)
        last_pos = self.last_robot_odom_pos.get(robot_name)
        if last_pos is not None:
            d_step = math.hypot(curr_x - last_pos[0], curr_y - last_pos[1])
            if d_step > 0.005:  # Lọc rung lắc tĩnh
                self.robot_travel_distance[robot_name] += d_step
        self.last_robot_odom_pos[robot_name] = (curr_x, curr_y)

        # Nếu xe đang làm việc và chưa bị hỏng
        current_task = self.robot_current_task[robot_name]
        if current_task and self.robot_status[robot_name] == 'BUSY':
            dist_to_goal = math.hypot(curr_x - current_task.target_x, curr_y - current_task.target_y)

            # Cự ly hoàn thành nhiệm vụ <= goal_tolerance (chuẩn 0.45m)
            if dist_to_goal <= self.goal_tolerance:
                current_task.status = "COMPLETED"
                current_task.completed_at = time.time()
                self.completed_count += 1
                self.robot_status[robot_name] = 'IDLE'
                self.robot_current_task[robot_name] = None

                self.get_logger().info(
                    f"🎯 [{robot_name}] HOÀN THÀNH {current_task.task_id} tại "
                    f"({current_task.target_x:.2f}, {current_task.target_y:.2f}) | "
                    f"Tiến độ: {self.completed_count}/{len(self.task_queue)}"
                )

                # Chế độ Continuous: sinh ngay đơn mới
                if self.task_mode == 'continuous':
                    new_t = self.generate_new_task()
                    self.get_logger().info(f"📦 [HỆ THỐNG] Đã tạo đơn mới {new_t.task_id}")

                # Chế độ Benchmark: Kiểm tra xem đã hoàn thành toàn bộ kịch bản chưa
                elif self.task_mode == 'benchmark':
                    all_done = all(t.status == "COMPLETED" for t in self.task_queue)
                    if all_done and self.finish_time is None:
                        self.finish_time = time.time()
                        self.makespan = round(self.finish_time - self.start_time, 2)

                        total_dist = sum(self.robot_travel_distance.values())
                        avg_dist = total_dist / max(1, len(self.robot_names))
                        workload_std = math.sqrt(
                            sum((d - avg_dist)**2 for d in self.robot_travel_distance.values()) / max(1, len(self.robot_names))
                        )
                        avg_lat = (sum(self.reallocation_latencies) / len(self.reallocation_latencies)) if self.reallocation_latencies else 0.0
                        completion_rate = (self.completed_count / len(self.task_queue)) * 100.0

                        self.get_logger().info(
                            f"\n🏆 ==========================================================================="
                            f"\n🏆 [NCKH BƯỚC 6] BÁO CÁO TỔNG KẾT ĐÁNH GIÁ HIỆU NĂNG THUẬT TOÁN ĐIỀU PHỐI"
                            f"\n🏆   • Thuật toán kiểm thử: {self.algorithm.upper()}"
                            f"\n🏆   • KPI 1 - Makespan (Tổng thời gian hoàn tất): {self.makespan:.2f} giây"
                            f"\n🏆   • KPI 2 - Tổng quãng đường di chuyển toàn đàn: {total_dist:.2f} m"
                            f"\n🏆             Chi tiết: " + ", ".join([f"{r}: {d:.2f}m" for r, d in self.robot_travel_distance.items()]) +
                            f"\n🏆   • KPI 3 - Độ cân bằng tải công việc (Workload StdDev): {workload_std:.2f} m"
                            f"\n🏆   • KPI 4 - Số lần thu hồi sự cố: {self.reclaimed_total} | Độ trễ tái phân bổ TB: {avg_lat:.2f}s"
                            f"\n🏆   • KPI 5 - Tỷ lệ hoàn thành nhiệm vụ: {completion_rate:.1f}% ({self.completed_count}/{len(self.task_queue)})"
                            f"\n🏆 ==========================================================================="
                        )

    def dispatch_loop(self):
        """Vòng lặp điều phối chính: quét xe rảnh, giám sát Watchdog FDIR và giao việc"""
        # --- 1. GIÁM SÁT WATCHDOG FDIR (Implicit Fault Detection) ---
        now = time.time()
        for r in self.robot_names:
            if self.robot_status[r] == 'BUSY' and r in self.connected_robots:
                last_t = self.last_heartbeat.get(r, now)
                # Nếu quá watchdog_timeout giây không nhận được cập nhật Odometry (xe mất kết nối ngầm)
                if (now - last_t) > self.watchdog_timeout:
                    self.get_logger().error(
                        f"🚨 [WATCHDOG FDIR] Mất tín hiệu truyền thông với xe [{r}] (Timeout: {now - last_t:.1f}s > {self.watchdog_timeout}s)! Tự động thu hồi nhiệm vụ!"
                    )
                    self.reclaim_task_from_robot(r, reason="Watchdog Communication Timeout")

        pending_tasks = [t for t in self.task_queue if t.status == "PENDING"]

        # Bắt đầu tính giờ Makespan khi có nhiệm vụ đầu tiên được giao
        if self.start_time is None and any(t.status == "ASSIGNED" for t in self.task_queue):
            self.start_time = time.time()

        # Tìm các robot đang rảnh VÀ đã online kết nối thực tế
        idle_robots = [
            r for r in self.robot_names
            if self.robot_status[r] == 'IDLE' and r in self.connected_robots
        ]

        if idle_robots and pending_tasks:
            if self.start_time is None:
                self.start_time = time.time()

            # --- KHỐI THUẬT TOÁN ĐIỀU PHỐI (Sẵn sàng cho Bước 6) ---
            if self.algorithm == 'fifo':
                self.dispatch_fifo(idle_robots, pending_tasks)
            elif self.algorithm == 'greedy':
                self.dispatch_greedy(idle_robots, pending_tasks)
            elif self.algorithm == 'distance_cost':
                self.dispatch_distance_cost(idle_robots, pending_tasks)
            else:
                self.dispatch_fifo(idle_robots, pending_tasks)

        # Xuất thống kê viễn trắc hệ thống thời gian thực ra /fleet/system_status
        self.publish_telemetry()

    def assign_task_to_robot(self, robot_name, task):
        """Thực hiện thủ tục gán việc và bắn tọa độ sang target_goal của xe"""
        task.status = "ASSIGNED"
        task.assigned_robot = robot_name
        task.assigned_at = time.time()
        self.last_heartbeat[robot_name] = time.time()  # Reset heartbeat khi giao việc
        self.robot_status[robot_name] = 'BUSY'
        self.robot_current_task[robot_name] = task

        goal_msg = Point()
        goal_msg.x = float(task.target_x)
        goal_msg.y = float(task.target_y)
        goal_msg.z = 0.0
        self.target_publishers[robot_name].publish(goal_msg)

        # Dịch chuyển vòng tròn đánh dấu mục tiêu trong Gazebo trùng màu với xe
        self.update_gazebo_marker(robot_name, float(task.target_x), float(task.target_y))

        reclaimed_tag = ""
        if task.reclaimed_at is not None:
            latency = time.time() - task.reclaimed_at
            self.reallocation_latencies.append(latency)
            reclaimed_tag = f" [TÁI PHÂN BỔ x{task.reclaimed_count} | Độ trễ: {latency:.2f}s]"
            task.reclaimed_at = None

        self.get_logger().info(
            f"🚚 [ĐIỀU PHỐI-{self.algorithm.upper()}] Giao {task.task_id} (x={task.target_x}, y={task.target_y})"
            f" cho [{robot_name}]{reclaimed_tag}"
        )

    def update_gazebo_marker(self, robot_name, x, y):
        """Dịch chuyển vòng tròn mục tiêu trong Gazebo trùng màu xe tới tọa độ đích"""
        try:
            import subprocess
            req_str = f'name: "target_{robot_name}", position: {{x: {x}, y: {y}, z: 0.005}}'
            subprocess.Popen([
                'gz', 'service', '-s', '/world/warehouse_world/set_pose',
                '--reqtype', 'gz.msgs.Pose',
                '--reptype', 'gz.msgs.Boolean',
                '--timeout', '300',
                '--req', req_str
            ], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        except Exception:
            pass

    def dispatch_fifo(self, idle_robots, pending_tasks):
        """Thuật toán cơ sở: Giao việc lần lượt theo thứ tự hàng đợi FIFO"""
        for robot_name in idle_robots:
            if pending_tasks:
                task = pending_tasks.pop(0)
                self.assign_task_to_robot(robot_name, task)

    def dispatch_greedy(self, idle_robots, pending_tasks):
        """
        Thuật toán 1 (Bước 6): Nearest-Available (Greedy)
        Gán việc gần nhất với vị trí hiện tại của từng xe đang rảnh.
        Độ phức tạp tính toán: O(M * K).
        """
        for robot_name in idle_robots:
            if not pending_tasks:
                break
            rx, ry = self.robot_poses[robot_name]
            best_task = min(
                pending_tasks,
                key=lambda t: math.hypot(rx - t.target_x, ry - t.target_y)
            )
            pending_tasks.remove(best_task)
            self.assign_task_to_robot(robot_name, best_task)

    def dispatch_distance_cost(self, idle_robots, pending_tasks):
        """
        Thuật toán 2 (Bước 6): Phân công tối ưu hóa chi phí khoảng cách toàn cục
        Sử dụng Hungarian / Kuhn-Munkres Algorithm (scipy.optimize.linear_sum_assignment)
        kết hợp Dynamic Priority Reallocation cho các nhiệm vụ bị thu hồi.
        Cực tiểu hóa hàm mục tiêu: min sum C_ij * x_ij
        với C_ij = d(robot_i, task_j) - priority_weight * reclaimed_count(task_j).
        Độ phức tạp tính toán: O(min(M, K)^2 * max(M, K)).
        """
        if not idle_robots or not pending_tasks:
            return

        try:
            M = len(idle_robots)
            K = len(pending_tasks)

            cost_matrix = np.zeros((M, K), dtype=float)

            for i, r_name in enumerate(idle_robots):
                rx, ry = self.robot_poses[r_name]
                for j, t in enumerate(pending_tasks):
                    dist = math.hypot(rx - t.target_x, ry - t.target_y)
                    # Ưu tiên giải cứu nhiệm vụ bị thu hồi do robot cũ gặp sự cố
                    penalty = self.priority_weight * t.reclaimed_count
                    cost_matrix[i, j] = dist - penalty

            # Dịch chuyển ma trận để min >= 0 (chuẩn Kuhn-Munkres)
            min_c = np.min(cost_matrix)
            if min_c < 0:
                cost_matrix_shifted = cost_matrix - min_c
            else:
                cost_matrix_shifted = cost_matrix

            row_ind, col_ind = linear_sum_assignment(cost_matrix_shifted)

            # Thu thập các nhiệm vụ được gán tối ưu
            assigned_pairs = []
            for r_idx, c_idx in zip(row_ind, col_ind):
                r_name = idle_robots[r_idx]
                task = pending_tasks[c_idx]
                assigned_pairs.append((r_name, task))

            # Thực hiện gán nhiệm vụ
            for r_name, task in assigned_pairs:
                if task in pending_tasks:
                    pending_tasks.remove(task)
                self.assign_task_to_robot(r_name, task)

        except Exception as e:
            self.get_logger().warn(f"⚠️ [HUNGARIAN] Lỗi giải ma trận ({e}), tự động chuyển về Greedy.")
            self.dispatch_greedy(idle_robots, pending_tasks)

    def publish_telemetry(self):
        """Xuất gói tin giám sát đầy đủ theo chuẩn JSON phục vụ trích xuất 5 KPI Bước 7"""
        in_progress = len([t for t in self.task_queue if t.status == "ASSIGNED"])
        pending = len([t for t in self.task_queue if t.status == "PENDING"])
        faulted = [r for r, s in self.robot_status.items() if s == 'FAULTED']

        total_dist = sum(self.robot_travel_distance.values())
        avg_dist = total_dist / max(1, len(self.robot_names))
        workload_std = math.sqrt(
            sum((d - avg_dist)**2 for d in self.robot_travel_distance.values()) / max(1, len(self.robot_names))
        )
        avg_lat = (sum(self.reallocation_latencies) / len(self.reallocation_latencies)) if self.reallocation_latencies else 0.0

        telemetry = {
            'algorithm': self.algorithm,
            'total_tasks': len(self.task_queue),
            'completed': self.completed_count,
            'in_progress': in_progress,
            'pending': pending,
            'faulted_robots': faulted,
            'reclaimed_events': self.reclaimed_total,
            'makespan': self.makespan if self.finish_time else (
                round(time.time() - self.start_time, 1) if self.start_time else 0.0
            ),
            'total_distance': round(total_dist, 2),
            'per_robot_distance': {r: round(d, 2) for r, d in self.robot_travel_distance.items()},
            'workload_std': round(workload_std, 2),
            'avg_reallocation_latency': round(avg_lat, 2),
            'all_completed': (self.completed_count == len(self.task_queue) and len(self.task_queue) > 0)
        }

        stat_msg = String()
        stat_msg.data = json.dumps(telemetry)
        self.status_pub.publish(stat_msg)


def main(args=None):
    rclpy.init(args=args)
    node = TaskManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
