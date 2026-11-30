#!/usr/bin/env python3
"""
NODE TIÊM SỰ CỐ GIẢ LẬP ĐỊNH THỜI & THEO MA TRẬN KỊCH BẢN (ADVANCED FAULT INJECTOR)
Đề tài NCKH: "Xây dựng nền tảng mô phỏng số bầy robot tự hành và bộ kịch bản sự cố
phục vụ đánh giá phân phối lại nhiệm vụ trên ROS 2 và Gazebo"

Cơ sở khoa học (FDIR - Fault Detection, Isolation and Recovery in Multi-Robot Systems):
1. Quản lý 12 kịch bản sự cố chuẩn hóa (12 Benchmark Scenarios) từ file config/scenarios.yaml:
   - 3 Giai đoạn thời gian (Temporal Phases): Early (12s), Mid (28s), Late (50s).
   - 4 Dạng lỗi & Quy mô (Fault Classes):
     * Single Permanent: 1 robot hỏng phần cứng vĩnh viễn (khóa động cơ).
     * Silent Comm Loss: Mất liên lạc ngầm để kiểm thử Watchdog FDIR của Task Manager.
     * Transient Self-Recovery: Sự cố tạm thời (15-20s) rồi phục hồi tái hòa nhập bầy.
     * Cascading Multi-Robot: 2 robot chết máy liên tiếp, bầy co cụm N=4 -> N=2.
2. Hỗ trợ 3 chế độ chạy linh hoạt:
   - 'scenario': Chạy theo scenario_id chỉ định (ví dụ scenario_01 đến scenario_12).
   - 'timed': Tiêm 1 lỗi đơn lẻ qua tham số dòng lệnh (target_robot, fault_time, fault_type).
   - 'manual': Chờ lệnh tiêm trực tiếp từ người dùng/script qua topic /fleet/inject_fault_cmd.
"""

import json
import os
import random
import time
import yaml

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from ament_index_python.packages import get_package_share_directory


class AdvancedFaultInjector(Node):
    def __init__(self):
        super().__init__('fault_injector')

        # 1. Tìm đường dẫn file kịch bản mặc định
        try:
            pkg_share = get_package_share_directory('fleet_gazebo')
            default_scen_path = os.path.join(pkg_share, 'config', 'scenarios.yaml')
        except Exception:
            default_scen_path = '/home/letrunghieu/fleet_ws/src/fleet_gazebo/config/scenarios.yaml'

        # 2. Khai báo tham số ROS 2 (ROS Parameters)
        self.declare_parameter('mode', 'timed')                 # 'scenario', 'timed', 'manual'
        self.declare_parameter('scenario_id', 'scenario_01')    # 'scenario_01' .. 'scenario_12'
        self.declare_parameter('scenario_file', default_scen_path)
        self.declare_parameter('target_robot', 'robot2')        # Dùng cho chế độ timed
        self.declare_parameter('fault_time', 15.0)              # Dùng cho chế độ timed
        self.declare_parameter('fault_type', 'motor_failure')   # Dùng cho chế độ timed
        self.declare_parameter('duration', -1.0)                # -1.0 = vĩnh viễn, >0 = tạm thời
        self.declare_parameter('available_robots', ['robot1', 'robot2', 'robot3', 'robot4'])

        self.mode = self.get_parameter('mode').get_parameter_value().string_value
        self.scenario_id = self.get_parameter('scenario_id').get_parameter_value().string_value
        self.scenario_file = self.get_parameter('scenario_file').get_parameter_value().string_value
        self.target_robot = self.get_parameter('target_robot').get_parameter_value().string_value
        self.fault_time = self.get_parameter('fault_time').get_parameter_value().double_value
        self.fault_type = self.get_parameter('fault_type').get_parameter_value().string_value
        self.duration = self.get_parameter('duration').get_parameter_value().double_value
        self.available_robots = self.get_parameter('available_robots').get_parameter_value().string_array_value

        # 3. Thiết lập Publishers & Subscribers
        self.fleet_fault_pub = self.create_publisher(String, '/fleet/fault_event', 10)
        self.robot_fault_pubs = {
            name: self.create_publisher(String, f'/{name}/fault', 10)
            for name in self.available_robots
        }
        self.create_subscription(String, '/fleet/inject_fault_cmd', self.manual_cmd_callback, 10)

        # Đăng ký đồng bộ mốc thời gian nhiệm vụ từ Task Manager
        self.mission_started = False
        self.create_subscription(String, '/fleet/system_status', self.status_callback, 10)

        # 4. Lập lịch các sự kiện sự cố (Scheduled Events Queue)
        self.start_time = time.time()
        self.scheduled_faults = []     # Danh sách các sự cố cần tiêm
        self.scheduled_recoveries = [] # Danh sách các sự cố cần phục hồi

        if self.mode == 'scenario':
            self.load_scenario_from_file()
        elif self.mode == 'timed':
            target = random.choice(self.available_robots) if self.target_robot == 'random' else self.target_robot
            self.scheduled_faults.append({
                'robot': target,
                'time': self.fault_time,
                'type': self.fault_type,
                'duration': self.duration,
                'injected': False
            })

        # Vòng lặp giám sát 10 Hz (mỗi 100ms)
        self.timer = self.create_timer(0.1, self.monitoring_loop)

        self.get_logger().info(
            f"\n⚡ ========================================================"
            f"\n⚡ [BƯỚC 5] ADVANCED FAULT INJECTOR ĐÃ KHỞI CHẠY!"
            f"\n⚡   • Chế độ: {self.mode.upper()}"
            f"\n⚡   • Kịch bản: {self.scenario_id if self.mode == 'scenario' else 'ĐƠN LẺ'}"
            f"\n⚡   • Tổng số sự cố lên lịch: {len(self.scheduled_faults)}"
            f"\n⚡ ========================================================"
        )

    def load_scenario_from_file(self):
        """Đọc và nạp kịch bản từ file YAML chuẩn"""
        if not os.path.exists(self.scenario_file):
            self.get_logger().error(f"❌ Không tìm thấy file kịch bản: {self.scenario_file}")
            return

        try:
            with open(self.scenario_file, 'r', encoding='utf-8') as f:
                data = yaml.safe_load(f)

            scenarios = data.get('scenarios', {})
            if self.scenario_id not in scenarios:
                self.get_logger().error(
                    f"❌ Không tìm thấy kịch bản '{self.scenario_id}' trong {self.scenario_file}!"
                )
                return

            scen_data = scenarios[self.scenario_id]
            self.get_logger().info(
                f"📋 Nạp kịch bản [{self.scenario_id}]: {scen_data.get('description', '')}"
            )

            for f_item in scen_data.get('faults', []):
                self.scheduled_faults.append({
                    'robot': f_item.get('robot'),
                    'time': float(f_item.get('time', 15.0)),
                    'type': f_item.get('type', 'motor_failure'),
                    'duration': float(f_item.get('duration', -1.0)),
                    'injected': False
                })

        except Exception as e:
            self.get_logger().error(f"❌ Lỗi khi đọc file scenarios.yaml: {str(e)}")

    def manual_cmd_callback(self, msg):
        """Nhận lệnh tiêm sự cố thủ công từ người dùng qua topic"""
        raw = msg.data.strip()
        target = 'robot2'
        f_type = 'motor_failure'
        dur = -1.0

        try:
            payload = json.loads(raw)
            target = payload.get('robot', target)
            f_type = payload.get('fault_type', f_type)
            dur = float(payload.get('duration', dur))
        except Exception:
            parts = raw.split()
            if len(parts) >= 1:
                target = parts[0]
            if len(parts) >= 2:
                f_type = parts[1]
            if len(parts) >= 3:
                try:
                    dur = float(parts[2])
                except Exception:
                    pass

        self.get_logger().warn(f"📥 [LỆNH THỦ CÔNG] Kích nổ tức thì: [{target}] | Lỗi: {f_type} | Thời lượng: {dur}s")
        self.inject_fault(target, f_type, dur)

    def inject_fault(self, robot_name, fault_type, duration=-1.0):
        """Phát tán sự kiện lỗi tới toàn hệ thống"""
        if robot_name not in self.available_robots:
            self.get_logger().error(f"❌ Robot '{robot_name}' không tồn tại trong bầy!")
            return

        elapsed = round(time.time() - self.start_time, 2)
        payload = {
            'event': 'INJECT_FAULT',
            'robot': robot_name,
            'fault_type': fault_type,
            'timestamp': round(time.time(), 3),
            'elapsed_sim_time': elapsed,
            'duration': duration,
            'severity': 'CRITICAL',
            'description': f"Sự cố hệ thống cấp độ {fault_type}"
        }

        msg = String()
        msg.data = json.dumps(payload)

        # Với lỗi mất liên lạc ngầm (comm_loss), không bắn lên kênh chung /fleet/fault_event
        # để kiểm thử khả năng phát hiện ngầm qua Watchdog của Task Manager!
        if fault_type != 'comm_loss':
            self.fleet_fault_pub.publish(msg)

        # Bắn trực tiếp vào xe bị nạn để xe ngắt động cơ / khóa cảm biến
        if robot_name in self.robot_fault_pubs:
            self.robot_fault_pubs[robot_name].publish(msg)

        self.get_logger().error(
            f"\n💥💥💥 [KÍCH HOẠT SỰ CỐ] Robot [{robot_name}] ĐÃ BỊ HẠ GỤC!"
            f"\n   • Loại lỗi: {fault_type.upper()}"
            f"\n   • Mốc thời gian: t = {elapsed}s"
            f"\n   • Chế độ báo: {'IMPLICIT (Mất liên lạc ngầm - chờ Watchdog)' if fault_type == 'comm_loss' else 'EXPLICIT (Báo tin khẩn)'}"
            f"\n   • Thời lượng: {'VĨNH VIỄN' if duration < 0 else f'{duration} giây'}"
        )

        # Nếu lỗi có thời hạn tự phục hồi (> 0), lên lịch phục hồi
        if duration > 0:
            recovery_time = (time.time() - self.start_time) + duration
            self.scheduled_recoveries.append({
                'robot': robot_name,
                'recovery_time': recovery_time,
                'recovered': False
            })

    def recover_fault(self, robot_name):
        """Phục hồi chức năng cho xe sau thời gian sự cố"""
        elapsed = round(time.time() - self.start_time, 2)
        payload = {
            'event': 'CLEAR_FAULT',
            'robot': robot_name,
            'timestamp': round(time.time(), 3),
            'elapsed_sim_time': elapsed,
            'status': 'RECOVERED'
        }
        msg = String()
        msg.data = json.dumps(payload)

        self.fleet_fault_pub.publish(msg)
        if robot_name in self.robot_fault_pubs:
            self.robot_fault_pubs[robot_name].publish(msg)

        self.get_logger().info(
            f"\n✨✨✨ [PHỤC HỒI THÀNH CÔNG] Robot [{robot_name}] ĐÃ HỒI PHỤC!"
            f"\n   • Mốc thời gian: t = {elapsed}s"
            f"\n   • Đã gửi tín hiệu CLEAR_FAULT tới Task Manager để tái gia nhập bầy!"
        )

    def status_callback(self, msg):
        """Đồng bộ thời điểm bắt đầu ca làm việc từ Task Manager"""
        if not self.mission_started:
            try:
                payload = json.loads(msg.data)
                # Khi có ít nhất 1 robot bắt đầu nhận việc hoặc hoàn thành
                if payload.get('in_progress', 0) > 0 or payload.get('completed', 0) > 0:
                    self.mission_started = True
                    self.start_time = time.time()
                    self.get_logger().info(
                        "⏱️ [ĐỒNG BỘ THỜI GIAN] Phát hiện ca làm việc đã bắt đầu! Đặt lại mốc t=0s cho ma trận sự cố."
                    )
            except Exception:
                pass

    def monitoring_loop(self):
        """Giám sát mốc thời gian thực để kích nổ sự cố và phục hồi"""
        # Nếu chưa phát hiện nhiệm vụ bắt đầu, chờ tối đa 12s rồi tự động chạy
        if not self.mission_started:
            if (time.time() - self.start_time) < 12.0:
                return
            else:
                self.mission_started = True
                self.start_time = time.time()

        elapsed = time.time() - self.start_time

        # 1. Kiểm tra các sự cố cần tiêm
        for item in self.scheduled_faults:
            if not item['injected'] and elapsed >= item['time']:
                item['injected'] = True
                self.inject_fault(item['robot'], item['type'], item['duration'])

        # 2. Kiểm tra các sự cố cần phục hồi
        for item in self.scheduled_recoveries:
            if not item['recovered'] and elapsed >= item['recovery_time']:
                item['recovered'] = True
                self.recover_fault(item['robot'])


def main(args=None):
    rclpy.init(args=args)
    node = AdvancedFaultInjector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
