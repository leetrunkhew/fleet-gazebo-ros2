import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    pkg_share = get_package_share_directory('fleet_gazebo')
    world_path = os.path.join(pkg_share, 'worlds', 'warehouse.sdf')
    robot_model_path = os.path.join(pkg_share, 'models', 'diff_bot.sdf')

    robots = [
        {'name': 'robot1', 'x': -3.0, 'y': -3.0, 'z': 0.05},
        {'name': 'robot2', 'x': -3.0, 'y':  3.0, 'z': 0.05},
        {'name': 'robot3', 'x':  3.0, 'y': -3.0, 'z': 0.05},
        {'name': 'robot4', 'x':  3.0, 'y':  3.0, 'z': 0.05},
    ]

    ld = LaunchDescription()

    # Bật Gazebo
    start_gazebo = ExecuteProcess(
        cmd=['gz', 'sim', '-r', world_path],
        output='screen'
    )
    ld.add_action(start_gazebo)

    for bot in robots:
        name = bot['name']
        x, y, z = str(bot['x']), str(bot['y']), str(bot['z'])

        # 1. Chọn model có màu sắc riêng cho từng xe (hoặc dùng diff_bot.sdf dự phòng)
        bot_model_path = os.path.join(pkg_share, 'models', f'diff_bot_{name}.sdf')
        if not os.path.exists(bot_model_path):
            bot_model_path = robot_model_path

        spawn_node = Node(
            package='ros_gz_sim',
            executable='create',
            arguments=[
                '-world', 'warehouse_world',
                '-file', bot_model_path,
                '-name', name,
                '-x', x, '-y', y, '-z', z
            ],
            output='screen'
        )
        ld.add_action(spawn_node)

        # 2. Cầu nối dữ liệu ros_gz_bridge
        gz_lidar_topic = f'/world/warehouse_world/model/{name}/link/chassis/sensor/lidar/scan'
        bridge_node = Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=[
                f'/model/{name}/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
                f'/model/{name}/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry',
                f'{gz_lidar_topic}@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan'
            ],
            remappings=[
                (f'/model/{name}/cmd_vel', f'/{name}/cmd_vel'),
                (f'/model/{name}/odometry', f'/{name}/odometry'),
                (gz_lidar_topic, f'/{name}/scan')
            ],
            output='screen'
        )
        ld.add_action(bridge_node)

        # 3. Tự động kích hoạt node tự hành cho từng xe
        nav_node = Node(
            package='fleet_gazebo',
            executable='obstacle_avoidance',
            parameters=[{
                'robot_name': name,
                'initial_x': float(bot['x']),
                'initial_y': float(bot['y']),
                'initial_yaw': 0.0
            }],
            output='screen'
        )
        ld.add_action(nav_node)

    # 4. Đối số dòng lệnh chọn thuật toán điều phối MRTA và chế độ chạy
    algorithm_arg = DeclareLaunchArgument(
        'algorithm',
        default_value='distance_cost',
        description='MRTA Dispatch Algorithm: fifo, greedy, distance_cost'
    )
    ld.add_action(algorithm_arg)

    task_mode_arg = DeclareLaunchArgument(
        'task_mode',
        default_value='continuous',
        description='Task Mode: continuous (chạy tuần hoàn liên tục) hoặc benchmark (12 đơn đo Makespan)'
    )
    ld.add_action(task_mode_arg)

    # 5. Kích hoạt trung tâm điều phối Task Manager
    task_manager_node = Node(
        package='fleet_gazebo',
        executable='task_manager',
        parameters=[{
            'algorithm': LaunchConfiguration('algorithm'),
            'task_mode': LaunchConfiguration('task_mode')
        }],
        output='screen'
    )
    ld.add_action(task_manager_node)

    return ld
