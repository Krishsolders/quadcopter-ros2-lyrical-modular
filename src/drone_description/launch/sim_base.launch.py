import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


VALID_WORLDS = ("mountain", "city", "forest", "disaster")


def _launch_setup(context):
    world = LaunchConfiguration("world").perform(context).strip().lower()
    headless = LaunchConfiguration("headless").perform(context).strip().lower()
    if world not in VALID_WORLDS:
        raise ValueError(f"Unsupported world '{world}'. Choose from: {', '.join(VALID_WORLDS)}")

    pkg_share = get_package_share_directory("drone_description")
    home = os.path.expanduser("~")
    share_parent = os.path.dirname(pkg_share)
    gz_resource_path = f"{share_parent}:{os.path.join(home, 'ros2_ws', 'src')}:{os.path.join(home, 'gz', 'models')}"

    gcs_cmd = [
        "python3",
        os.path.join(pkg_share, "gcs_dashboard.py"),
        "--world", world,
        "--manage-sim",
    ]
    if headless in ("true", "1", "yes"):
        gcs_cmd.append("--headless")

    return [
        SetEnvironmentVariable(name="GZ_SIM_RESOURCE_PATH", value=gz_resource_path),
        SetEnvironmentVariable(name="QT_QPA_PLATFORM", value="xcb"),
        SetEnvironmentVariable(name="__NV_PRIME_RENDER_OFFLOAD", value="1"),
        SetEnvironmentVariable(name="__GLX_VENDOR_LIBRARY_NAME", value="nvidia"),
        SetEnvironmentVariable(
            name="__EGL_VENDOR_LIBRARY_FILENAMES",
            value="/usr/share/glvnd/egl_vendor.d/10_nvidia.json",
        ),
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            name="gz_bridge",
            output="screen",
            arguments=[
                "/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist",
                "/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry",
                "/imu/data@sensor_msgs/msg/Imu[gz.msgs.IMU",
                "/altimeter/range@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan",
                "/baro/pressure@sensor_msgs/msg/FluidPressure[gz.msgs.FluidPressure",
                "/mag/data@sensor_msgs/msg/MagneticField[gz.msgs.MagneticField",
                "/prop/front_left/cmd_vel@std_msgs/msg/Float64]gz.msgs.Double",
                "/prop/front_right/cmd_vel@std_msgs/msg/Float64]gz.msgs.Double",
                "/prop/Back_left/cmd_vel@std_msgs/msg/Float64]gz.msgs.Double",
                "/prop/Back_right/cmd_vel@std_msgs/msg/Float64]gz.msgs.Double",
            ],
        ),
        ExecuteProcess(cmd=gcs_cmd, output="screen"),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "world",
            default_value="mountain",
            description="Rigid Gazebo world to load: mountain | city | forest | disaster",
        ),
        DeclareLaunchArgument(
            "headless",
            default_value="false",
            description="Run Gazebo Sim server headlessly (-s)",
        ),
        OpaqueFunction(function=_launch_setup),
    ])
