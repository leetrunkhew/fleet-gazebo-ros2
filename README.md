# Fleet Gazebo — Nền tảng mô phỏng bầy robot tự hành & bộ kịch bản sự cố (ROS 2 + Gazebo)

Dự án thuộc đề tài NCKH: **"Xây dựng nền tảng mô phỏng số bầy robot tự hành và bộ kịch bản sự cố phục vụ đánh giá phân phối lại nhiệm vụ trên ROS 2 và Gazebo"**.

---

## 1. Cấu trúc thư mục

```text
fleet_ws/
├── .agents/
│   └── skills/
│       └── ros2-benchmark/SKILL.md   # Skill chuẩn hóa quy trình chạy benchmark & vẽ biểu đồ
├── AGENTS.md                         # Quy tắc workspace cho Antigravity
├── README.md                         # Tài liệu hướng dẫn dự án
├── .gitignore                        # Loại trừ build/, install/, log/, __pycache__/, file khóa Office
├── reports/                          # Kết quả thực nghiệm & báo cáo NCKH
│   ├── experiments_results.csv       # Dữ liệu chi tiết 78 lượt chạy
│   ├── benchmark_summary.json        # Thống kê tổng hợp Mean ± StdDev
│   └── figures/                      # Các biểu đồ KPI (300 DPI)
└── src/
    └── fleet_gazebo/                 # Package ROS 2 (ament_python)
        ├── config/scenarios.yaml     # Ma trận 12 kịch bản sự cố chuẩn hóa
        ├── fleet_gazebo/             # Mã nguồn các node ROS 2 & module benchmark
        ├── launch/                   # File launch Gazebo + bridge + điều hướng + điều phối
        ├── models/                   # Mô hình robot vi sai SDF (robot1..robot4)
        ├── worlds/                   # Môi trường kho hàng Gazebo (warehouse.sdf)
        ├── test/                     # Kiểm thử linter mặc định (copyright, flake8, pep257)
        ├── package.xml
        └── setup.py
```

---

## 2. Thành phần hệ thống & Các node ROS 2

- **`launch/multi_robot.launch.py`**: Khởi chạy Gazebo Harmonic (`warehouse.sdf`), spawn 4 robot (`robot1`–`robot4`), thiết lập `ros_gz_bridge` (`/cmd_vel`, `/odometry`, `/scan`), kích hoạt node điều hướng cho từng xe và `task_manager`.
- **`obstacle_avoidance`** (`fleet_gazebo/obstacle_avoidance.py`): Bộ điều hướng cục bộ sử dụng thuật toán **VFH+** (Vector Field Histogram Plus), hỗ trợ deadband góc lái, xoay tại chỗ và phản ứng khi có sự cố.
- **`task_manager`** (`fleet_gazebo/task_manager.py`): Trung tâm điều phối **MRTA** (Multi-Robot Task Allocation) với máy trạng thái nhiệm vụ (`PENDING → ASSIGNED → COMPLETED | RECLAIMED`), hỗ trợ các thuật toán `fifo`, `greedy`, `distance_cost` (Hungarian Optimization) và cơ chế **Watchdog FDIR** thu hồi nhiệm vụ khi robot gặp lỗi.
- **`fault_injector`** (`fleet_gazebo/fault_injector.py`): Bộ tiêm sự cố theo ma trận 12 kịch bản trong `config/scenarios.yaml` (`Early`/`Mid`/`Late` × `Permanent`/`Silent Comm`/`Transient`/`Cascading`) với 3 chế độ: `scenario`, `timed`, `manual`.
- **`run_benchmark`** (`fleet_gazebo/run_benchmark.py`): Chạy thực nghiệm đối chứng tự động **13 kịch bản** (1 Baseline + 12 kịch bản sự cố) × **2 thuật toán** (`greedy`, `distance_cost`) × **3 seeds** = **78 lượt chạy**, xuất `reports/experiments_results.csv` và `reports/benchmark_summary.json`.
- **`plot_results`** (`fleet_gazebo/plot_results.py`): Đọc `reports/benchmark_summary.json` và xuất 5 biểu đồ KPI chuẩn khoa học (300 DPI) vào `reports/figures/`.

---

## 3. Yêu cầu môi trường

- **Hệ điều hành**: Ubuntu 24.04 LTS
- **ROS 2**: Jazzy (`/opt/ros/jazzy`)
- **Simulator**: Gazebo Harmonic (`gz sim`), `ros_gz_sim`, `ros_gz_bridge`
- **Python**: 3.12 (`numpy`, `scipy`, `matplotlib`, `pyyaml`)

---

## 4. Hướng dẫn Build & Chạy

### Build workspace
```bash
cd /home/letrunghieu/fleet_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

### Chạy mô phỏng Gazebo + 4 robot
```bash
ros2 launch fleet_gazebo multi_robot.launch.py algorithm:=distance_cost task_mode:=benchmark
```

### Tiêm sự cố theo kịch bản (trên terminal khác đã `source install/setup.bash`)
```bash
ros2 run fleet_gazebo fault_injector --ros-args -p mode:=scenario -p scenario_id:=scenario_01
```

### Chạy bộ thực nghiệm Benchmark (78 lượt) & xuất biểu đồ KPI
```bash
ros2 run fleet_gazebo run_benchmark
ros2 run fleet_gazebo plot_results
```

---

## 5. Lưu ý đồng bộ giữa Ubuntu & Windows 11

- Workspace này dùng GitHub để đồng bộ mã nguồn, báo cáo, `AGENTS.md` và `.agents/skills/` giữa Ubuntu (môi trường build/chạy ROS 2 + Gazebo) và Windows 11 (soạn thảo báo cáo/xem tài liệu).
- Lưu ý: `run_benchmark.py` và `plot_results.py` hiện đang đặt mặc định `ws_dir = '/home/letrunghieu/fleet_ws'` để chạy trực tiếp trên Ubuntu.
