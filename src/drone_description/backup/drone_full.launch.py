import os
from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction, SetEnvironmentVariable
from launch_ros.actions import Node

def generate_launch_description():
    home = os.path.expanduser('~')
    pkg_src = os.path.join(home, 'ros2_ws', 'src', 'drone_description')
    urdf_path = os.path.join(pkg_src, 'urdf', 'Final assembly 2.urdf')
    gz_resource_path = f"{os.path.join(home, 'ros2_ws', 'src')}:{os.path.join(home, '.gz', 'models')}"

    return LaunchDescription([
        # 1. Set Gazebo Resource Path for meshes
        SetEnvironmentVariable(name='GZ_SIM_RESOURCE_PATH', value=gz_resource_path),

        # 2. Launch Gazebo Sim unpaused (-r)
        ExecuteProcess(
            cmd=['gz', 'sim', '-r', 'empty.sdf'],
            output='screen'
        ),

        # 3. Spawn Drone after 3 seconds so Gazebo server is initialized
        TimerAction(
            period=3.0,
            actions=[
                Node(
                    package='ros_gz_sim',
                    executable='create',
                    arguments=[
                        '-world', 'empty',
                        '-name', 'drone',
                        '-file', urdf_path,
                        '-z', '0.5'
                    ],
                    output='screen'
                )
            ]
        ),

        # 4. ROS 2 <-> Gazebo Parameter Bridge
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=[
                '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
                '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
                '/imu/data@sensor_msgs/msg/Imu[gz.msgs.IMU',
                '/altimeter/range@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
                '/world/empty/model/drone/link/base_link/sensor/imu_sensor/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
                '/world/empty/model/drone/link/base_link/sensor/altimeter/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
                '/prop/front_left/cmd_vel@std_msgs/msg/Float64]gz.msgs.Double',
                '/prop/front_right/cmd_vel@std_msgs/msg/Float64]gz.msgs.Double',
                '/prop/Back_left/cmd_vel@std_msgs/msg/Float64]gz.msgs.Double',
                '/prop/Back_right/cmd_vel@std_msgs/msg/Float64]gz.msgs.Double',
            ],
            remappings=[
                ('/world/empty/model/drone/link/base_link/sensor/imu_sensor/imu', '/imu/data'),
                ('/world/empty/model/drone/link/base_link/sensor/altimeter/scan', '/altimeter/range'),
            ],
            output='screen'
        ),

        # 5. ESP32 Wi-Fi UDP Receiver Node
        ExecuteProcess(
            cmd=['python3', os.path.join(pkg_src, 'esp32_imu_node.py')],
            output='screen'
        ),

        # 6. Physical ESP32 IMU Monitor Dashboard
        ExecuteProcess(
            cmd=['python3', os.path.join(pkg_src, 'esp32_dashboard.py')],
            output='screen'
        ),

        # 7. Simulated Drone Flight Control Dashboard (delayed 4s until drone spawns)
        TimerAction(
            period=4.0,
            actions=[
                ExecuteProcess(
                    cmd=['python3', os.path.join(pkg_src, 'flight_dashboard.py')],
                    output='screen'
                )
            ]
        )
    ])
