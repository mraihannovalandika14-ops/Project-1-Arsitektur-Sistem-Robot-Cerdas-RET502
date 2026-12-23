"""Launch: Gazebo Harmonic + spawn robot + ros_gz_bridge + navigator otonom + RViz2.

Arena 4.0 x 4.0 m (pusat 0,0), grid 0.8 m = A1..E5.
  - Robot spawn : (x=1.50, y=-1.60) -> sel E1 (kolom E, baris 1)
  - Yaw         : pi/2 rad (1.5707963) -> menghadap UTARA (+Y). Yaw Gazebo diukur dari +X berlawanan arah
                  jarum jam: 0 = Timur, pi/2 = UTARA, pi = Barat.
  - Bola biru docking: (1.85, -1.30), segaris dengan jalur bawah (antara balok biru & balok teal)

TF tree:  map -> odom -> base_link -> (roda, kamera, caster)
  * odom -> base_link : pose asli simulator (plugin OdometryPublisher, bridge /tf)
  * map  -> odom      : dipublikasikan autonomous_navigator (static) setelah odometri pertama diterima
  * base_link -> ...  : robot_state_publisher (+ /joint_states)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, LogInfo,
                            RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('uts_robot_kki')
    ros_gz_sim = get_package_share_directory('ros_gz_sim')

    world_file = os.path.join(pkg, 'worlds', 'kki_field.sdf')
    xacro_file = os.path.join(pkg, 'urdf', 'robot.urdf.xacro')
    rviz_file = os.path.join(pkg, 'rviz', 'config.rviz')

    # ---------- Argumen ----------
    args = [
        DeclareLaunchArgument('x', default_value='1.50', description='Spawn X (m)'),
        DeclareLaunchArgument('y', default_value='-1.60', description='Spawn Y (m), area E1'),
        DeclareLaunchArgument('z', default_value='0.045', description='Spawn Z (m)'),
        DeclareLaunchArgument('yaw', default_value='1.5707963', description='Yaw (rad); pi/2 = menghadap UTARA (+Y)'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('photo_dir', default_value=os.path.expanduser('~/uts_robot_photos')),
    ]

    # ---------- Gazebo Sim ----------
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(ros_gz_sim, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': f'-r {world_file}', 'on_exit_shutdown': 'true'}.items(),
    )

    # ---------- robot_description ----------
    robot_description = ParameterValue(
        Command([FindExecutable(name='xacro'), ' ', xacro_file]), value_type=str)

    rsp = Node(
        package='robot_state_publisher', executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        output='screen')

    # ---------- Spawn robot di titik START, menghadap UTARA ----------
    # Spawn tidak lagi memakai timer buta. Urutannya berbasis peristiwa:
    #   1) wait_gz   : menunggu service /world/kki_field/create milik Gazebo benar-benar tersedia
    #   2) spawn     : dijalankan HANYA setelah wait_gz selesai (OnProcessExit)
    #   3) verify    : memastikan robot sungguh ada di simulasi (pesan /odom dari Gazebo diterima)
    #   4) respawn   : bila verify gagal, spawn diulang sekali
    spawn_args = ['-world', 'kki_field', '-name', 'uts_robot', '-topic', 'robot_description',
                  '-x', LaunchConfiguration('x'), '-y', LaunchConfiguration('y'),
                  '-z', LaunchConfiguration('z'), '-Y', LaunchConfiguration('yaw')]

    wait_gz = ExecuteProcess(
        cmd=['bash', '-c',
             'for i in $(seq 1 240); do '
             'if gz service -l 2>/dev/null | grep -q "/world/kki_field/create"; then '
             'echo "[spawn] Gazebo siap (service create tersedia)"; sleep 2; exit 0; fi; '
             'sleep 0.5; done; '
             'echo "[spawn] PERINGATAN: timeout menunggu Gazebo, spawn tetap dicoba"; exit 0'],
        output='screen')

    spawn = Node(package='ros_gz_sim', executable='create', output='screen', arguments=spawn_args)
    respawn = Node(package='ros_gz_sim', executable='create', output='screen', arguments=spawn_args)

    verify = ExecuteProcess(
        cmd=['bash', '-c',
             'timeout 25 ros2 topic echo --once /odom --field header.frame_id >/dev/null 2>&1'],
        output='screen')

    def _after_verify(event, context):
        if event.returncode != 0:
            return [LogInfo(msg='[spawn] /odom belum diterima -> robot belum terdaftar di Gazebo, spawn ulang'),
                    respawn]
        return [LogInfo(msg='[spawn] OK: robot terdaftar di Gazebo (/odom diterima)')]

    spawn_after_gz_ready = RegisterEventHandler(OnProcessExit(
        target_action=wait_gz,
        on_exit=[LogInfo(msg='[spawn] Gazebo siap -> spawn robot uts_robot'), spawn]))
    verify_after_spawn = RegisterEventHandler(OnProcessExit(
        target_action=spawn, on_exit=[verify]))
    result_after_verify = RegisterEventHandler(OnProcessExit(
        target_action=verify, on_exit=_after_verify))

    # ---------- Bridge ros_gz_bridge ----------
    #  '['  = Gz -> ROS 2 ,  ']' = ROS 2 -> Gz
    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', output='screen',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',          # pose asli (tanpa drift)
            '/odom_wheel@nav_msgs/msg/Odometry[gz.msgs.Odometry',    # odometri encoder roda (referensi)
            '/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',              # odom -> base_link
            '/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
            '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
            '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
        ])

    # ---------- Node otonom ----------
    navigator = Node(
        package='uts_robot_kki', executable='autonomous_navigator', output='screen',
        parameters=[{
            'use_sim_time': True,
            'spawn_x': ParameterValue(LaunchConfiguration('x'), value_type=float),
            'spawn_y': ParameterValue(LaunchConfiguration('y'), value_type=float),
            'spawn_yaw': ParameterValue(LaunchConfiguration('yaw'), value_type=float),
            'photo_dir': LaunchConfiguration('photo_dir'),
        }])

    # ---------- RViz2 ----------
    rviz = Node(
        package='rviz2', executable='rviz2', arguments=['-d', rviz_file],
        parameters=[{'use_sim_time': True}], output='log',
        condition=IfCondition(LaunchConfiguration('use_rviz')))

    return LaunchDescription(args + [gz_sim, rsp, bridge, wait_gz, spawn_after_gz_ready, verify_after_spawn,
                                     result_after_verify, navigator, rviz])
