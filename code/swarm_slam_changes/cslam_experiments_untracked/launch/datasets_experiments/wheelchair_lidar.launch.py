"""Single-robot run of Swarm-SLAM (cslam) on a Livox lidar wheelchair bag.
Plays the bag, remaps /livox/lidar -> /r0/pointcloud, runs RTAB-Map ICP odometry and the cslam back-end.
Inter-robot closures are off (one robot). Tested target: ROS 2 Humble."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (TimerAction, OpaqueFunction, DeclareLaunchArgument,
                            IncludeLaunchDescription, ExecuteProcess)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node, SetParameter
from launch.substitutions import LaunchConfiguration


def launch_setup(context, *args, **kwargs):
    share = get_package_share_directory("cslam_experiments")
    config_path = os.path.join(share, "config/")
    config_file = LaunchConfiguration('config_file').perform(context)
    rate = float(LaunchConfiguration('rate').perform(context))
    delay = float(LaunchConfiguration('launch_delay_s').perform(context)) / rate
    bag_file = LaunchConfiguration('bag_file').perform(context)
    lidar_frame = LaunchConfiguration('lidar_frame').perform(context)

    schedule = [
        # every node follows the bag's clock (/clock), not the computer's clock
        SetParameter(name='use_sim_time', value=True),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, "launch", "cslam", "cslam_lidar.launch.py")),
            launch_arguments={
                "config_path": config_path,
                "config_file": config_file,
                "robot_id": "0",
                "namespace": "/r0",
                "max_nb_robots": "1",
                "enable_simulated_rendezvous": "false",
                "rendezvous_schedule_file": os.path.join(share, "config", "rendezvous", "graco_ground.config"),
            }.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(share, 'launch', 'odometry', 'rtabmap_s3e_lidar_odometry.launch.py')),
            launch_arguments={
                'log_level': "info",
                "namespace": "/r0",
                "robot_id": "0",
                "wait_imu_to_init": "false",
                "frame_id": lidar_frame,
                "use_sim_time": "true",
            }.items()),
    ]
    # play only the lidar; IMU and the chair's /odom are not used by the ICP odometry
    schedule.append(TimerAction(
        period=delay,
        actions=[ExecuteProcess(
            cmd=['ros2', 'bag', 'play', bag_file, '--clock', '-r', str(rate),
                 '--topics', '/livox/lidar', '--remap', '/livox/lidar:=/r0/pointcloud'],
            name='bag', output='screen')]))
    # map the lidar frame to base_link; verify lidar_frame against the bag (see README)
    return schedule


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('bag_file', default_value='/path/to/run_01'),
        DeclareLaunchArgument('launch_delay_s', default_value='10'),
        DeclareLaunchArgument('config_file', default_value='wheelchair_lidar.yaml'),
        DeclareLaunchArgument('rate', default_value='0.5'),
        DeclareLaunchArgument('lidar_frame', default_value='livox_frame'),
        OpaqueFunction(function=launch_setup),
    ])
