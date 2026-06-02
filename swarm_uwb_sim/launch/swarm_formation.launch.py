"""
Launch: Formation Control
Suporta dois modos: 'leader_follower' e 'consensus'

Exemplo leader_follower:
  ros2 launch swarm_uwb_sim swarm_formation.launch.py \
    mode:=leader_follower leader_id:=1 goal_x:=2.0 goal_y:=1.0

Exemplo consensus:
  ros2 launch swarm_uwb_sim swarm_formation.launch.py \
    mode:=consensus goal_x:=1.5 goal_y:=1.5
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context, *args, **kwargs):
    num_robots  = int(LaunchConfiguration('num_robots').perform(context))
    layout_size = float(LaunchConfiguration('layout_size').perform(context))
    uwb_noise   = float(LaunchConfiguration('uwb_noise_std').perform(context))
    mode        = LaunchConfiguration('mode').perform(context)
    leader_id   = int(LaunchConfiguration('leader_id').perform(context))
    goal_x      = float(LaunchConfiguration('goal_x').perform(context))
    goal_y      = float(LaunchConfiguration('goal_y').perform(context))
    k_form      = float(LaunchConfiguration('k_formation').perform(context))
    k_goal      = float(LaunchConfiguration('k_goal').perform(context))
    max_speed   = float(LaunchConfiguration('max_speed').perform(context))
    spacing     = float(LaunchConfiguration('formation_spacing').perform(context))

    common = [{'num_robots': num_robots}, {'layout_size': layout_size}]

    # Offsets de formação escalados pelo spacing
    # Quadrado centrado em 0 — ajusta para outras formas
    s = spacing / 2.0
    formation_offsets = [
        -s, -s,   # robot_1
         s, -s,   # robot_2
         s,  s,   # robot_3
        -s,  s,   # robot_4
    ]
    # Extender para mais robots (linha)
    for i in range(4, num_robots):
        formation_offsets += [float((i-4)*spacing - spacing), -s]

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
                executable='formation_controller',
                name=f'formation_robot_{i}',
                output='screen',
                parameters=[{
                    'robot_id':          i,
                    'mode':              mode,
                    'leader_id':         leader_id,
                    'goal_x':            goal_x,
                    'goal_y':            goal_y,
                    'k_formation':       k_form,
                    'k_goal':            k_goal,
                    'max_speed':         max_speed,
                    'formation_offsets': formation_offsets,
                }]
            )
        )

    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('num_robots',         default_value='4'),
        DeclareLaunchArgument('layout_size',        default_value='1.0'),
        DeclareLaunchArgument('uwb_noise_std',      default_value='0.05'),
        DeclareLaunchArgument('mode',               default_value='leader_follower'),
        DeclareLaunchArgument('leader_id',          default_value='1'),
        DeclareLaunchArgument('goal_x',             default_value='2.0'),
        DeclareLaunchArgument('goal_y',             default_value='1.0'),
        DeclareLaunchArgument('k_formation',        default_value='2.0'),
        DeclareLaunchArgument('k_goal',             default_value='1.2'),
        DeclareLaunchArgument('max_speed',          default_value='0.25'),
        DeclareLaunchArgument('formation_spacing',  default_value='0.50'),
        OpaqueFunction(function=launch_setup),
    ])
