"""
Launch: Flocking (Boids)
Lança o sistema de localização + algoritmo de flocking para cada robot.

Args:
  num_robots    – número de robots
  layout_size   – tamanho do layout inicial (m)
  goal_x/goal_y – alvo global do swarm
  separation_dist, neighbour_radius, w_separation, w_alignment, w_cohesion
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context, *args, **kwargs):
    num_robots   = int(LaunchConfiguration('num_robots').perform(context))
    layout_size  = float(LaunchConfiguration('layout_size').perform(context))
    uwb_noise    = float(LaunchConfiguration('uwb_noise_std').perform(context))
    goal_x       = float(LaunchConfiguration('goal_x').perform(context))
    goal_y       = float(LaunchConfiguration('goal_y').perform(context))
    sep_dist     = float(LaunchConfiguration('separation_dist').perform(context))
    nb_radius    = float(LaunchConfiguration('neighbour_radius').perform(context))
    w_sep        = float(LaunchConfiguration('w_separation').perform(context))
    w_ali        = float(LaunchConfiguration('w_alignment').perform(context))
    w_coh        = float(LaunchConfiguration('w_cohesion').perform(context))
    max_speed    = float(LaunchConfiguration('max_speed').perform(context))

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

    # Um nó de flocking por robot
    for i in range(1, num_robots + 1):
        nodes.append(
            Node(
                package='swarm_uwb_sim',
                executable='flocking_controller',
                name=f'flocking_robot_{i}',
                output='screen',
                parameters=[{
                    'robot_id':         i,
                    'goal_x':           goal_x,
                    'goal_y':           goal_y,
                    'separation_dist':  sep_dist,
                    'neighbour_radius': nb_radius,
                    'w_separation':     w_sep,
                    'w_alignment':      w_ali,
                    'w_cohesion':       w_coh,
                    'max_speed':        max_speed,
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
        DeclareLaunchArgument('goal_y',           default_value='2.0'),
        DeclareLaunchArgument('separation_dist',  default_value='0.30'),
        DeclareLaunchArgument('neighbour_radius', default_value='1.50'),
        DeclareLaunchArgument('w_separation',     default_value='2.0'),
        DeclareLaunchArgument('w_alignment',      default_value='1.0'),
        DeclareLaunchArgument('w_cohesion',       default_value='1.0'),
        DeclareLaunchArgument('max_speed',        default_value='0.25'),
        OpaqueFunction(function=launch_setup),
    ])
