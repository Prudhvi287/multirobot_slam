import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import (TimerAction, OpaqueFunction, PushLaunchConfigurations,
                            PopLaunchConfigurations, DeclareLaunchArgument,
                            IncludeLaunchDescription, ExecuteProcess)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration


def launch_setup(context, *args, **kwargs):
    share = get_package_share_directory("cslam_experiments")
    config_path = os.path.join(share, "config/")
    config_file = LaunchConfiguration('config_file').perform(context)
    max_nb_robots = int(LaunchConfiguration('max_nb_robots').perform(context))
    launch_delay_s = float(LaunchConfiguration('launch_delay_s').perform(context))
    rate = float(LaunchConfiguration('rate').perform(context))
    bag_file = LaunchConfiguration('bag_file').perform(context)
    launch_delay_s = launch_delay_s / rate

    schedule = []
    for i in range(max_nb_robots):
        schedule.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(share, "launch", "cslam", "cslam_lidar.launch.py")),
            launch_arguments={
                "config_path": config_path,
                "config_file": config_file,
                "robot_id": str(i),
                "namespace": "/r" + str(i),
                "max_nb_robots": str(max_nb_robots),
                "enable_simulated_rendezvous": LaunchConfiguration('enable_simulated_rendezvous'),
                "rendezvous_schedule_file": os.path.join(
                    share, "config", "rendezvous",
                    LaunchConfiguration('rendezvous_config').perform(context)),
            }.items()))
        # same ICP odometry as GRACO; IMU not played, so do not wait for it
        schedule.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(share, 'launch', 'odometry', 'rtabmap_s3e_lidar_odometry.launch.py')),
            launch_arguments={
                'log_level': "info",
                "namespace": "/r" + str(i),
                "robot_id": str(i),
                "wait_imu_to_init": "false",
            }.items()))

    # one bag, both robots: jackalN/... -> /rN/...
    remaps, topics = [], []
    for i in range(max_nb_robots):
        j = 'jackal' + str(i)
        for src, dst in ((j + '/points_raw', '/r%d/pointcloud' % i), (j + '/gps/fix', '/r%d/gps/fix' % i)):
            remaps.append(src + ':=' + dst)
            topics.append(src)
    schedule.append(TimerAction(
        period=launch_delay_s,
        actions=[ExecuteProcess(
            cmd=['ros2', 'bag', 'play', bag_file, '-r', str(rate), '--topics'] + topics + ['--remap'] + remaps,
            name='bag', output='screen')]))

    schedule.append(Node(package="tf2_ros", executable="static_transform_publisher",
                         arguments="0 0 0 0 0 0 velodyne base_link".split(" ")))
    return schedule


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('max_nb_robots', default_value='2'),
        DeclareLaunchArgument('bag_file', default_value='/media/prudhvi/Skyeris/multirobot_slam/Kitti Datasets/kitti08_2'),
        DeclareLaunchArgument('launch_delay_s', default_value='10'),
        DeclareLaunchArgument('config_file', default_value='kitti08_lidar.yaml'),
        DeclareLaunchArgument('rate', default_value='0.5'),
        DeclareLaunchArgument('enable_simulated_rendezvous', default_value='false'),
        DeclareLaunchArgument('rendezvous_config', default_value='graco_ground.config'),
        OpaqueFunction(function=launch_setup)
    ])
