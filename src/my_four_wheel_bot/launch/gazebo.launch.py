import os
from launch_ros.parameter_descriptions import ParameterValue
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch.event_handlers import OnProcessExit
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg_dir = get_package_share_directory('my_four_wheel_bot')
    xacro_file = os.path.join(pkg_dir, 'urdf', 'robot.urdf.xacro')
    world_file = os.path.join(pkg_dir, 'worlds', 'rl_arena.world')

    # get_package_share_directory() 指向 install/.../share/，不是 src/。
    # 若 CMakeLists 没有把 worlds/ 装进去，这个路径不存在，gzserver 会静默
    # 回退到空世界(现象：启动后只有小车)
    if not os.path.isfile(world_file):
        raise FileNotFoundError(
            f'World file not found: {world_file}\n'
            'Check that CMakeLists.txt installs the worlds/ directory '
            'and that colcon build has been run.')

    declare_world = DeclareLaunchArgument(
        'world', default_value=world_file,
        description='Absolute path to the Gazebo .world file')

    # gui 可配置：无图形桌面时用 gui:=false 无头启动（gzserver 照常运行）
    declare_gui = DeclareLaunchArgument(
        'gui', default_value='true',
        description='Launch gzclient GUI (set false for headless)')

    # 1. 启动 Gazebo（world 经 LaunchConfiguration 传给 gazebo_ros）
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('gazebo_ros'),
                'launch', 'gazebo.launch.py'
            )
        ),
        launch_arguments={
            'world': LaunchConfiguration('world'),
            'gui': LaunchConfiguration('gui')
        }.items()
    )

    # 2. 解析 Xacro
    robot_description = ParameterValue(
        Command([FindExecutable(name="xacro"), " ", xacro_file]),
        value_type=str
    )

    # 3. 启动状态发布
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        output='screen'
    )

    # 4. 将模型生成到 Gazebo
    spawn_entity = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=['-topic', 'robot_description', '-entity', 'four_wheel_bot'],
        output='screen'
    )

    # 5. 加载控制器 (严格等待 spawn_entity 结束)
    load_joint_state_broadcaster = Node(
        package='controller_manager', executable='spawner', arguments=['joint_state_broadcaster'], output='screen'
    )
    load_diff_drive_controller = Node(
        package='controller_manager', executable='spawner', arguments=['diff_drive_controller'], output='screen'
    )

    delay_spawners = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn_entity,
            on_exit=[load_joint_state_broadcaster, load_diff_drive_controller],
        )
    )

    bumper_brake_node = Node(
        package='my_four_wheel_bot',
        executable='bumper_brake.py',
        name='bumper_brake',
        output='screen',
    )

    gazebo_env_node = Node(
        package='my_four_wheel_bot',
        executable='gazebo_env.py',
        name='gazebo_env',
        output='screen',
    )

    return LaunchDescription([
        declare_world,
        declare_gui,
        gazebo,
        robot_state_publisher,
        spawn_entity,
        delay_spawners,
#        bumper_brake_node,
        # gazebo_env_node 不随 launch 自动启动：它是「跑 3 个 episode 就退出」的
        # 手动测试主程序，与 gzserver/控制器同时启动会抢跑并卡在等传感器上。
        # 等 Gazebo 完全起来后另开终端：ros2 run my_four_wheel_bot gazebo_env.py
        # gazebo_env_node,
    ])
