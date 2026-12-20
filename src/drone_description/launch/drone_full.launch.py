import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, ExecuteProcess, TimerAction, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    home = os.path.expanduser('~')
    pkg_src = os.path.join(home, 'ros2_ws', 'src', 'drone_description')
    urdf_path = os.path.join(pkg_src, 'urdf', 'Final assembly 2.urdf')
    world_path = os.path.join(pkg_src, 'worlds', 'mountain_world.sdf')
    gz_resource_path = f"{os.path.join(home, 'ros2_ws', 'src')}:{os.path.join(home, 'gz', 'models')}"
    ros_gz_sim_dir = get_package_share_directory('ros_gz_sim')

    return LaunchDescription([
        SetEnvironmentVariable(name='GZ_SIM_RESOURCE_PATH', value=gz_resource_path),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(ros_gz_sim_dir, 'launch', 'gz_sim.launch.py')
            ),
            launch_arguments={'gz_args': f'-r {world_path}'}.items(),
        ),

        TimerAction(period=3.0, actions=[
            Node(package='ros_gz_sim', executable='create',
                 arguments=['-name', 'drone', '-file', urdf_path, '-z', '0.25']),

            Node(package='ros_gz_bridge', executable='parameter_bridge',
                 arguments=[
                     '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
                     '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
                     '/imu/data@sensor_msgs/msg/Imu[gz.msgs.IMU',
                     '/altimeter/range@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
                     '/baro/pressure@sensor_msgs/msg/FluidPressure[gz.msgs.FluidPressure',
                     '/mag/data@sensor_msgs/msg/MagneticField[gz.msgs.MagneticField',
                     '/prop/front_left/cmd_vel@std_msgs/msg/Float64]gz.msgs.Double',
                     '/prop/front_right/cmd_vel@std_msgs/msg/Float64]gz.msgs.Double',
                     '/prop/Back_left/cmd_vel@std_msgs/msg/Float64]gz.msgs.Double',
                     '/prop/Back_right/cmd_vel@std_msgs/msg/Float64]gz.msgs.Double',
                 ]),
        ]),

        TimerAction(period=4.0, actions=[
            ExecuteProcess(cmd=['python3', os.path.join(pkg_src, 'flight_dashboard.py')]),
        ])
    ])
