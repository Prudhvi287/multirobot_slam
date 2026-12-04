"""Two wheelchair bags treated as two robots (r0 = run_01, r1 = small_run_01).
CAVEAT: both bags come from the SAME wheelchair, recorded minutes apart. Results show whether the
inter-robot loop-closure path works across two sessions; they are not evidence of two independent robots."""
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
    bags = [LaunchConfiguration('bag_r0').perform(context), LaunchConfiguration('bag_r1').perform(context)]
    lidar_frame = LaunchConfiguration('lidar_frame').perform(context)

    # every node follows the clock of the bag that carries --clock (run_01)
    schedule = [SetParameter(name='use_sim_time', value=True)]
    for i in range(2):
        schedule.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, "launch", "cslam", "cslam_lidar.launch.py")),
            launch_arguments={
                "config_path": config_path, "config_file": config_file,
                "robot_id": str(i), "namespace": "/r%d" % i, "max_nb_robots": "2",
                "enable_simulated_rendezvous": "false",
                "rendezvous_schedule_file": os.path.join(share, "config", "rendezvous", "graco_ground.config"),
            }.items()))
        schedule.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(share, 'launch', 'odometry', 'rtabmap_s3e_lidar_odometry.launch.py')),
            launch_arguments={'log_level': "info", "namespace": "/r%d" % i,
                              "robot_id": str(i), "wait_imu_to_init": "false",
                              "frame_id": lidar_frame, "use_sim_time": "true"}.items()))
        # each bag plays only its lidar, into its own namespace
        schedule.append(TimerAction(period=delay, actions=[ExecuteProcess(
            cmd=['ros2', 'bag', 'play', bags[i]] + (['--clock'] if i == 0 else []) + ['-r', str(rate), '--topics', '/livox/lidar',
                 '--remap', '/livox/lidar:=/r%d/pointcloud' % i],
            name='bag_r%d' % i, output='screen')]))
    return schedule


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('bag_r0', default_value='/path/to/run_01'),
        DeclareLaunchArgument('bag_r1', default_value='/path/to/small_run_01'),
        DeclareLaunchArgument('launch_delay_s', default_value='10'),
        DeclareLaunchArgument('config_file', default_value='wheelchair_lidar.yaml'),
        DeclareLaunchArgument('rate', default_value='0.5'),
        DeclareLaunchArgument('lidar_frame', default_value='livox_frame'),
        OpaqueFunction(function=launch_setup),
    ])
