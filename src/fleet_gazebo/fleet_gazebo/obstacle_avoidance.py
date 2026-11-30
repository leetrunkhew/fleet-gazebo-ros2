#!/usr/bin/env python3
"""
NODE ĐIỀU HƯỚNG CỤC BỘ TỰ HÀNH & NÉ VA CHẠM (VFH+ / VECTOR FIELD HISTOGRAM PLUS)
Đề tài NCKH: "Xây dựng nền tảng mô phỏng số bầy robot tự hành trên ROS 2 và Gazebo"

Khắc phục triệt để các lỗi tồn tại trong các giải thuật cục bộ đơn giản (APF / Bang-Bang):
1. Khử triệt để hiện tượng vung lắc / dích dắc (Wobbling / Limit-Cycle Hunting) khi đường thoáng:
   - Áp dụng Deadband góc lái (|e| < 0.06 rad -> omega = 0.0) giúp robot chạy thẳng tắp như mũi tên.
   - Hàm bão hòa mượt hyperbolic tangent (tanh) thay cho P-control giật cục.
2. Khử triệt để bẫy cực tiểu địa phương (Local Minima) và hành vi né vật cồng kềnh trước các khối hộp:
   - Thuật toán VFH+ (Borenstein & Ulrich): Phóng chiếu bán kính thân xe R_safe = 0.35m lên 360 tia LiDAR,
     chủ động chặn các góc có nguy cơ va chạm và quét tìm các hành lang mở (Valleys).
   - Chọn hành lang mở tối ưu bám sát hướng đích nhất thay vì triệt tiêu lực kéo đẩy.
   - Khi lệch góc lớn (> 40 độ): Tự động xoay tại chỗ (Turn-in-place) dứt khoát rồi mới tăng tốc,
     không cua vòng tròn rộng vụng về đâm vào tường.
3. Đồng bộ chuẩn xác hệ tọa độ World Frame với Task Manager & Gazebo Visual Markers:
   - Tích hợp tọa độ điểm xuất phát (initial_x, initial_y, initial_yaw) vào Odometry.
"""

import math
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String


class VFHAutonomousNavigator(Node):
    def __init__(self):
        super().__init__('autonomous_navigator')

        # 1. Khai báo tham số ROS 2
        self.declare_parameter('robot_name', 'robot1')
        self.declare_parameter('initial_x', 0.0)
        self.declare_parameter('initial_y', 0.0)
        self.declare_parameter('initial_yaw', 0.0)

        self.robot_name = self.get_parameter('robot_name').get_parameter_value().string_value
        self.initial_x = self.get_parameter('initial_x').get_parameter_value().double_value
        self.initial_y = self.get_parameter('initial_y').get_parameter_value().double_value
        self.initial_yaw = self.get_parameter('initial_yaw').get_parameter_value().double_value

        # 2. Tọa độ và hướng chuẩn trong hệ tọa độ World
        self.current_x = self.initial_x
        self.current_y = self.initial_y
        self.current_yaw = self.initial_yaw
        self.target_x = None
        self.target_y = None

        # 3. Trạng thái hoạt động & an toàn
        self.is_faulted = False
        self.emergency_reverse_timer = 0
        self.emergency_turn_dir = 1.0
        self.last_pos = (self.initial_x, self.initial_y)
        self.stuck_check_count = 0
        self.stuck_counter = 0

        # Dữ liệu cảm biến LiDAR mới nhất
        self.scan_msg = None

        # 4. Thiết lập Subscribers & Publishers
        self.create_subscription(LaserScan, f'/{self.robot_name}/scan', self.scan_callback, 10)
        self.create_subscription(Odometry, f'/{self.robot_name}/odometry', self.odom_callback, 10)
        self.create_subscription(Point, f'/{self.robot_name}/target_goal', self.goal_callback, 10)
        self.create_subscription(String, f'/{self.robot_name}/fault', self.fault_callback, 10)
        self.create_subscription(String, '/fleet/fault_event', self.fleet_fault_callback, 10)

        self.cmd_pub = self.create_publisher(Twist, f'/{self.robot_name}/cmd_vel', 10)

        # 5. Vòng lặp điều khiển thời gian thực 10 Hz (chu kỳ 100ms)
        self.timer = self.create_timer(0.1, self.control_loop)
        self.get_logger().info(
            f"🚀 [VFH+ Navigator] Kích hoạt cho [{self.robot_name}] | "
            f"Tọa độ gốc: ({self.initial_x:.2f}, {self.initial_y:.2f})"
        )

    def goal_callback(self, msg):
        self.target_x = msg.x
        self.target_y = msg.y
        self.emergency_reverse_timer = 0
        self.get_logger().info(
            f"📍 [{self.robot_name}] Nhận nhiệm vụ tại World: ({self.target_x:.2f}, {self.target_y:.2f})"
        )

    def odom_callback(self, msg):
        """Chuyển đổi Odometry bánh xe từ gốc xe sang hệ quy chiếu chuẩn World"""
        raw_x = msg.pose.pose.position.x
        raw_y = msg.pose.pose.position.y

        # Phép biến đổi Affine 2D dựa trên tọa độ xuất phát (initial_x, initial_y, initial_yaw)
        cos_0 = math.cos(self.initial_yaw)
        sin_0 = math.sin(self.initial_yaw)
        self.current_x = self.initial_x + (raw_x * cos_0 - raw_y * sin_0)
        self.current_y = self.initial_y + (raw_x * sin_0 + raw_y * cos_0)

        # Giải mã Quaternion -> Yaw và cộng góc quay ban đầu
        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        raw_yaw = math.atan2(siny_cosp, cosy_cosp)
        self.current_yaw = self.normalize_angle(self.initial_yaw + raw_yaw)

    def scan_callback(self, msg):
        self.scan_msg = msg

    def fault_callback(self, msg):
        self.handle_fault_msg(msg.data.strip())

    def fleet_fault_callback(self, msg):
        self.handle_fault_msg(msg.data.strip())

    def handle_fault_msg(self, raw_data):
        import json
        try:
            payload = json.loads(raw_data)
            target = payload.get('robot', '')
            event = payload.get('event', 'INJECT_FAULT')
            if target == self.robot_name:
                if event == 'CLEAR_FAULT':
                    self.is_faulted = False
                    self.get_logger().info(f"✨ [{self.robot_name}] SỰ CỐ ĐÃ KHẮC PHỤC: Mở khóa động cơ, sẵn sàng hoạt động!")
                elif event == 'INJECT_FAULT':
                    self.trigger_fault(payload.get('fault_type', 'Lỗi phần cứng'))
        except Exception:
            if self.robot_name in raw_data:
                self.trigger_fault("Tín hiệu lỗi trực tiếp")

    def trigger_fault(self, reason):
        if not self.is_faulted:
            self.is_faulted = True
            self.get_logger().error(f"🚨 [{self.robot_name}] SỰ CỐ: Dừng khẩn cấp toàn bộ động cơ! ({reason})")
            stop = Twist()
            self.cmd_pub.publish(stop)

    @staticmethod
    def normalize_angle(angle):
        """Chuẩn hóa góc về khoảng [-pi, +pi]"""
        while angle > math.pi:
            angle -= 2.0 * math.pi
        while angle < -math.pi:
            angle += 2.0 * math.pi
        return angle

    def control_loop(self):
        cmd = Twist()

        # 1. Xe bị sự cố -> Dừng hoàn toàn
        if self.is_faulted:
            self.cmd_pub.publish(cmd)
            return

        # 2. Chưa có mục tiêu -> Dừng xe đợi việc
        if self.target_x is None or self.target_y is None:
            self.cmd_pub.publish(cmd)
            return

        # Cự ly Euclidean đến đích
        dist_to_goal = math.hypot(self.target_x - self.current_x, self.target_y - self.current_y)

        # 3. ĐÃ ĐẾN ĐÍCH: Bán kính mục tiêu chuẩn 0.42m
        if dist_to_goal <= 0.42:
            cmd.linear.x = 0.0
            cmd.angular.z = 0.0
            self.cmd_pub.publish(cmd)
            return

        # 4. CHẾ ĐỘ LÙI THOÁT HIỂM (EMERGENCY RECOVERY)
        if self.emergency_reverse_timer > 0:
            self.emergency_reverse_timer -= 1
            cmd.linear.x = -0.15
            cmd.angular.z = self.emergency_turn_dir * 0.8
            self.cmd_pub.publish(cmd)
            return

        # 5. GIÁM SÁT KẸT CƠ HỌC (Stuck Detection)
        self.stuck_check_count += 1
        if self.stuck_check_count >= 25:  # Kiểm tra mỗi 2.5 giây
            self.stuck_check_count = 0
            moved = math.hypot(self.current_x - self.last_pos[0], self.current_y - self.last_pos[1])
            self.last_pos = (self.current_x, self.current_y)
            if moved < 0.05 and dist_to_goal > 0.5:
                self.stuck_counter += 1
                if self.stuck_counter >= 2:
                    self.get_logger().warn(f"⚠️ [{self.robot_name}] Phát hiện kẹt cơ học! Kích hoạt lùi thoát hiểm.")
                    self.emergency_reverse_timer = 6
                    self.emergency_turn_dir = 1.0
                    self.stuck_counter = 0
            else:
                self.stuck_counter = 0

        # =====================================================================
        # 6. THUẬT TOÁN ĐIỀU HƯỚNG VFH+ (VECTOR FIELD HISTOGRAM PLUS)
        # =====================================================================
        # Góc hướng tới đích trong hệ quy chiếu robot
        goal_world_yaw = math.atan2(self.target_y - self.current_y, self.target_x - self.current_x)
        goal_rel_yaw = self.normalize_angle(goal_world_yaw - self.current_yaw)

        # Thông số hình học VFH+
        R_SAFE = 0.35          # Bán kính vùng an toàn thân xe (m) (thân xe R=0.20m + đệm 0.15m)
        D_HORIZON = 1.05       # Tầm quét phát hiện chướng ngại vật (m)
        D_CRIT = 0.28          # Khoảng cách khẩn cấp nguy cơ va chạm vỏ xe (m)

        # Lấy dữ liệu LaserScan
        ranges = self.scan_msg.ranges if self.scan_msg else []
        num_rays = len(ranges)

        min_front_dist = 10.0
        left_clearance_sum = 0.0
        right_clearance_sum = 0.0

        # Tập các hướng ứng viên (Candidate Directions) từ -120 đến +120 độ, bước 5 độ
        candidate_angles = [math.radians(deg) for deg in range(-120, 125, 5)]
        candidate_blocked = [False] * len(candidate_angles)
        candidate_clearance = [D_HORIZON] * len(candidate_angles)

        if num_rays > 0:
            angle_min = self.scan_msg.angle_min
            angle_inc = self.scan_msg.angle_increment

            for i, r in enumerate(ranges):
                if math.isnan(r) or math.isinf(r) or r < 0.18:
                    continue

                ray_angle = self.normalize_angle(angle_min + i * angle_inc)

                # Theo dõi cự ly cản trước mặt và 2 bên
                if abs(ray_angle) < math.radians(35):
                    if r < min_front_dist:
                        min_front_dist = r

                if 0.0 < ray_angle < math.radians(90):
                    left_clearance_sum += min(r, 2.5)
                elif -math.radians(90) < ray_angle < 0.0:
                    right_clearance_sum += min(r, 2.5)

                # Chỉ xét các điểm cản nằm trong tầm quan sát D_HORIZON
                if r < D_HORIZON:
                    # Tính góc mở bị che khuất bởi vật cản (Obstacle Masking Half-Angle)
                    gamma = math.pi / 2.0 if r <= R_SAFE else math.asin(R_SAFE / r)

                    # Đánh dấu các hướng ứng viên bị chắn bởi cản này
                    for k, cand_ang in enumerate(candidate_angles):
                        diff = abs(self.normalize_angle(ray_angle - cand_ang))
                        if diff <= gamma:
                            candidate_blocked[k] = True
                            if r < candidate_clearance[k]:
                                candidate_clearance[k] = r

        # Kiểm tra khoảng cách nguy hiểm phía trước mũi xe
        if min_front_dist < D_CRIT:
            self.emergency_reverse_timer = 5
            self.emergency_turn_dir = 1.0 if left_clearance_sum >= right_clearance_sum else -1.0
            cmd.linear.x = -0.15
            cmd.angular.z = self.emergency_turn_dir * 0.8
            self.cmd_pub.publish(cmd)
            return

        # --- CHỌN HƯỚNG ĐI TỐI ƯU (VALLEY SELECTION) ---
        best_heading = None

        # Kiểm tra xem đường thẳng nối thẳng đến đích có hoàn toàn thông thoáng không
        goal_in_range = abs(goal_rel_yaw) <= math.radians(120)
        direct_path_clear = False

        if goal_in_range and num_rays > 0:
            # Kiểm tra xem có cản nào nằm trong hình quạt hẹp nối đến đích không
            direct_blocked = False
            for i, r in enumerate(ranges):
                if math.isnan(r) or math.isinf(r) or r < 0.18:
                    continue
                ray_angle = self.normalize_angle(angle_min + i * angle_inc)
                ang_diff = abs(self.normalize_angle(ray_angle - goal_rel_yaw))
                if ang_diff < math.radians(22):
                    # Nếu có cản ở cự ly gần hơn đích và < 1.1m
                    if r < min(dist_to_goal, 1.1):
                        direct_blocked = True
                        break
            if not direct_blocked:
                direct_path_clear = True

        if direct_path_clear:
            # Đường thẳng đến đích thông thoáng -> Đi thẳng trực tiếp!
            best_heading = goal_rel_yaw
        else:
            # Có vật cản chắn đường thẳng -> Tìm hành lang mở (Valley) tối ưu
            best_cost = float('inf')
            for k, cand_ang in enumerate(candidate_angles):
                if not candidate_blocked[k]:
                    # Hàm đánh giá chi phí (Cost Function):
                    # 1. Độ lệch so với hướng đích (trọng số 1.0)
                    # 2. Độ lệch so với hướng mũi xe hiện tại (trọng số 0.3 - ưu tiên chuyển động mượt)
                    # 3. Phần thưởng không gian thông thoáng (trừ điểm khi cự ly cản xa)
                    goal_dev = abs(self.normalize_angle(cand_ang - goal_rel_yaw))
                    head_dev = abs(cand_ang)
                    clearance_bonus = candidate_clearance[k] / D_HORIZON
                    cost = goal_dev + 0.30 * head_dev - 0.20 * clearance_bonus

                    if cost < best_cost:
                        best_cost = cost
                        best_heading = cand_ang

        # Nếu bị bao vây không còn hành lang tiến:
        if best_heading is None:
            cmd.linear.x = 0.0
            cmd.angular.z = 0.9 if left_clearance_sum >= right_clearance_sum else -0.9
            self.cmd_pub.publish(cmd)
            return

        # =====================================================================
        # 7. BỘ ĐIỀU KHIỂN CHUYỂN ĐỘNG MƯỢT MÀ & CHÍNH XÁC (SMOOTH CONTROLLER)
        # =====================================================================
        steering_err = best_heading
        abs_err = abs(steering_err)

        # --- A. KHỬ WOBBLING: VÙNG CHẾT GÓC LÁI (DEADBAND) ---
        # Khi mũi xe đã hướng đúng hành lang (lệch < 0.06 rad ~ 3.4 độ):
        # KHÔNG điều khiển góc quay (omega = 0.0) -> Xe di chuyển thẳng tắp như mũi tên!
        if abs_err < 0.06:
            cmd.angular.z = 0.0
            # Vận tốc tiến tối đa theo cự ly đích
            cruise_speed = min(0.35, max(0.18, 0.55 * dist_to_goal))
            if min_front_dist < 0.75:
                cruise_speed *= (min_front_dist / 0.75)
            cmd.linear.x = max(0.12, cruise_speed)

        # --- B. LƯỢN NÉ CẢN MƯỢT MÀ (MODERATE TURNING: 3.4 độ đến 40 độ) ---
        elif abs_err <= math.radians(40):
            # Điều khiển phi tuyến bằng hàm tanh: bão hòa mượt ở ±1.2 rad/s, không giật
            cmd.angular.z = 1.2 * math.tanh(2.2 * steering_err)
            # Giảm nhẹ tốc độ tiến tỷ lệ theo bình phương cos góc lệch
            base_speed = min(0.32, max(0.12, 0.50 * dist_to_goal))
            if min_front_dist < 0.70:
                base_speed *= (min_front_dist / 0.70)
            cmd.linear.x = max(0.08, base_speed * (math.cos(steering_err) ** 2))

        # --- C. XOAY TẠI CHỖ DỨT KHOÁT (LARGE ANGLE: > 40 độ) ---
        # Khi cần bẻ góc gắt hoặc quay đầu: Dừng tiến, xoay tại chỗ dứt khoát
        # Khử hoàn toàn hiện tượng cua vòng tròn rộng vụng về đâm vào tường/vật cản!
        else:
            cmd.linear.x = 0.0
            turn_direction = 1.0 if steering_err > 0 else -1.0
            cmd.angular.z = turn_direction * 1.0

        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = VFHAutonomousNavigator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
