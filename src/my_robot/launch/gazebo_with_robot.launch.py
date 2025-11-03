from launch import LaunchDescription
from launch.actions import ExecuteProcess, DeclareLaunchArgument, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import os


def generate_launch_description():
    # URDF 경로
    urdf_file = os.path.join(
        os.path.dirname(__file__), '..', 'urdf', 'turtlebot3_with_sensors.urdf'
    )
    with open(urdf_file, 'r') as f:
        urdf_content = f.read()

    # World 파일 파라미터
    world_arg = DeclareLaunchArgument(
        'world',
        default_value='/opt/ros/humble/share/gazebo_ros/worlds/empty.world',
        description='Gazebo world file path'
    )

    # 1) gzserver (물리/플러그인)
    gzserver_proc = ExecuteProcess(
        cmd=[
            'gzserver', LaunchConfiguration('world'), '--verbose',
            '-s', 'libgazebo_ros_init.so',
            '-s', 'libgazebo_ros_factory.so'
        ],
        output='screen'
    )

    # 2) gzclient (GUI) — llvmpipe 소프트웨어 렌더링 + 모델DB 대기 차단 + 1초 지연
    gzclient_proc = TimerAction(
        period=1.0,   # 서버가 먼저 뜨도록 약간 지연
        actions=[
            ExecuteProcess(
                cmd=['gzclient', '--verbose'],
                additional_env={
                    # 소프트웨어 렌더링 강제
                    'LIBGL_ALWAYS_SOFTWARE': '1',
                    'MESA_LOADER_DRIVER_OVERRIDE': 'llvmpipe',
                    # 일부 환경에서 Qt 하드웨어 통합 비활성화가 도움 됨
                    'QT_XCB_GL_INTEGRATION': 'none',
                    'QT_QUICK_BACKEND': 'software',
                    # 외부 모델 DB 접속 대기 때문에 멈춘 듯 보이는 현상 방지
                    'GAZEBO_MODEL_DATABASE_URI': '',
                    'GZ_MODEL_DATABASE_URI': ''
                },
                output='screen'
            )
        ]
    )

    # 3) 로봇 상태 퍼블리셔
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': urdf_content}]
    )

    # 4) Gazebo에 로봇 스폰
    spawner = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=['-entity', 'my_robot', '-file', urdf_file],
        output='screen'
    )

    # 5) 3D LiDAR → 2D LaserScan 변환 + 필터링
    pointcloud_to_scan = Node(
        package='pointcloud_to_laserscan',
        executable='pointcloud_to_laserscan_node',
        name='pointcloud_to_laserscan',
        parameters=[{
            'target_frame': 'base_scan',
            'transform_tolerance': 0.01,
            'min_height': 0.15,          # 바닥 제외 (15cm 이상)
            'max_height': 1.8,           # 천장 제외 (1.8m 이하)
            'angle_min': -3.14159,       # -180도
            'angle_max':  3.14159,       # +180도
            'angle_increment': 0.0087,   # ≈0.5도
            'scan_time': 0.1,
            'range_min': 0.3,            # 30cm 이하 제외
            'range_max': 30.0,           # 최대 30m
            'use_inf': True,
            'inf_epsilon': 1.0
        }],
        remappings=[
            ('cloud_in', '/velodyne_points'),  # 3D 입력
            ('scan', '/scan_filtered')         # 필터링된 2D 출력
        ],
        output='screen'
    )

    # 필요 시: base_link → base_scan 고정 TF가 없으면 주석 해제
    # static_tf = Node(
    #     package='tf2_ros',
    #     executable='static_transform_publisher',
    #     arguments=['0', '0', '0', '0', '0', '0', 'base_link', 'base_scan'],
    #     output='screen'
    # )

    return LaunchDescription([
        world_arg,
        gzserver_proc,
        gzclient_proc,
        robot_state_publisher,
        spawner,
        pointcloud_to_scan,
        # static_tf,  # 필요할 때만 사용
    ])