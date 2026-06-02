from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch.actions import OpaqueFunction


def launch_setup(context, *args, **kwargs):
    num_robots  = int(LaunchConfiguration('num_robots').perform(context))
    layout_size = float(LaunchConfiguration('layout_size').perform(context))
    uwb_noise   = float(LaunchConfiguration('uwb_noise_std').perform(context))

    common = [{'num_robots': num_robots}, {'layout_size': layout_size}]

    return [
        Node(package='swarm_uwb_sim', executable='robot_motion_simulator',
             name='robot_motion_simulator', output='screen', parameters=common),
        Node(package='swarm_uwb_sim', executable='uwb_simulator',
             name='uwb_simulator', output='screen',
             parameters=common + [{'uwb_noise_std': uwb_noise}, {'uwb_rate_hz': 10.0}]),
        Node(package='swarm_uwb_sim', executable='sensor_simulator',
             name='sensor_simulator', output='screen', parameters=common),
        Node(package='swarm_uwb_sim', executable='relative_localizer',
             name='relative_localizer', output='screen',
             parameters=common + [{'uwb_noise_std': uwb_noise}]),
        Node(package='swarm_uwb_sim', executable='robot_spawner',
             name='robot_spawner', output='screen'),
        Node(package='swarm_uwb_sim', executable='swarm_visualizer',
             name='swarm_visualizer', output='screen', parameters=common),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('num_robots',   default_value='4'),
        DeclareLaunchArgument('layout_size',  default_value='1.0'),
        DeclareLaunchArgument('uwb_noise_std', default_value='0.05'),
        OpaqueFunction(function=launch_setup),
    ])
