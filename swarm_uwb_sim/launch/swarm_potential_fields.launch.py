"""
Launch: Potential Fields (APF)
Cada robot navega para um goal individual usando APF.
Goals por default: todos para (2.0, 0.0) — ajusta por robot se quiseres.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context, *args, **kwargs):
    num_robots  = int(LaunchConfiguration('num_robots').perform(context))
    layout_size = float(LaunchConfiguration('layout_size').perform(context))
    uwb_noise   = float(LaunchConfiguration('uwb_noise_std').perform(context))
    goal_x      = float(LaunchConfiguration('goal_x').perform(context))
    goal_y      = float(LaunchConfiguration('goal_y').perform(context))
    k_att       = float(LaunchConfiguration('k_att').perform(context))
    k_rep       = float(LaunchConfiguration('k_rep').perform(context))
    obs_r       = float(LaunchConfiguration('obstacle_radius').perform(context))
    max_speed   = float(LaunchConfiguration('max_speed').perform(context))

    common = [{'num_robots': num_robots}, {'layout_size': layout_size}]

    nodes = [
        Node(package='swarm_uwb_sim', executable='robot_motion_simulator',
             name='robot_motion_simulator', output='screen', parameters=common),
        Node(package='swarm_uwb_sim', executable='uwb_simulator',
             name='uwb_simulator', output='screen',
             parameters=common + [{'uwb_noise_std': uwb_noise},
                                   {'uwb_rate_hz': 10.0}]),
        Node(package='swarm_uwb_sim', executable='sensor_simulator',
             name='sensor_simulator', output='screen', parameters=common),
        Node(package='swarm_uwb_sim', executable='relative_localizer',
             name='relative_localizer', output='screen',
             parameters=common + [{'uwb_noise_std': uwb_noise}]),
        Node(package='swarm_uwb_sim', executable='robot_spawner',
             name='robot_spawner', output='screen'),
        Node(package='swarm_uwb_sim', executable='swarm_visualizer',
             name='swarm_visualizer', output='screen', parameters=common),
        Node(package='swarm_uwb_sim', executable='swarm_manager',
             name='swarm_manager', output='screen',
             parameters=[{'num_robots': num_robots}]),
    ]

    for i in range(1, num_robots + 1):
        nodes.append(
            Node(
                package='swarm_uwb_sim',
                executable='potential_field_controller',
                name=f'apf_robot_{i}',
                output='screen',
                parameters=[{
                    'robot_id':        i,
                    'goal_x':          goal_x,
                    'goal_y':          goal_y,
                    'k_att':           k_att,
                    'k_rep':           k_rep,
                    'obstacle_radius': obs_r,
                    'max_speed':       max_speed,
                }]
            )
        )

    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('num_robots',       default_value='4'),
        DeclareLaunchArgument('layout_size',      default_value='1.0'),
        DeclareLaunchArgument('uwb_noise_std',    default_value='0.05'),
        DeclareLaunchArgument('goal_x',           default_value='2.0'),
        DeclareLaunchArgument('goal_y',           default_value='0.0'),
        DeclareLaunchArgument('k_att',            default_value='1.2'),
        DeclareLaunchArgument('k_rep',            default_value='0.4'),
        DeclareLaunchArgument('obstacle_radius',  default_value='0.50'),
        DeclareLaunchArgument('max_speed',        default_value='0.25'),
        OpaqueFunction(function=launch_setup),
    ])
