"""
Launch: Point-to-Point Navigation
==================================
Lança localização + controlador PTP para cada robot.
Goals iniciais definidos por argumento ou via tópico em runtime.

Exemplos:
  # Todos para (1.5, 1.0)
  ros2 launch swarm_uwb_sim swarm_goto.launch.py \
    goal_x:=1.5 goal_y:=1.0

  # Goals individuais por robot (em runtime, sem recompilar):
  ros2 topic pub --once /robot_1/set_goal geometry_msgs/msg/Point "{x: 1.0, y: 0.5}"
  ros2 topic pub --once /robot_2/set_goal geometry_msgs/msg/Point "{x: 1.0, y: -0.5}"
  ros2 topic pub --once /robot_3/set_goal geometry_msgs/msg/Point "{x: 2.0, y: 0.5}"
  ros2 topic pub --once /robot_4/set_goal geometry_msgs/msg/Point "{x: 2.0, y: -0.5}"

  # Ver estado de cada robot
  ros2 topic echo /robot_1/goal_status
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
    max_speed   = float(LaunchConfiguration('max_speed').perform(context))
    safe_dist   = float(LaunchConfiguration('safe_dist').perform(context))

    common = [{'num_robots': num_robots}, {'layout_size': layout_size}]

    nodes = [
        # ── Simulação base ────────────────────────────────────────────────────
        Node(package='swarm_uwb_sim', executable='robot_motion_simulator',
             name='robot_motion_simulator', output='screen',
             parameters=common),

        Node(package='swarm_uwb_sim', executable='uwb_simulator',
             name='uwb_simulator', output='screen',
             parameters=common + [{'uwb_noise_std': uwb_noise},
                                   {'uwb_rate_hz': 10.0}]),

        Node(package='swarm_uwb_sim', executable='sensor_simulator',
             name='sensor_simulator', output='screen',
             parameters=common),

        Node(package='swarm_uwb_sim', executable='relative_localizer',
             name='relative_localizer', output='screen',
             parameters=common + [{'uwb_noise_std': uwb_noise}]),

        Node(package='swarm_uwb_sim', executable='robot_spawner',
             name='robot_spawner', output='screen'),

        Node(package='swarm_uwb_sim', executable='swarm_visualizer',
             name='swarm_visualizer', output='screen',
             parameters=common),
    ]

    # ── Um controlador PTP por robot ──────────────────────────────────────────
    for i in range(1, num_robots + 1):
        nodes.append(
            Node(
                package='swarm_uwb_sim',
                executable='point_to_point_controller',
                name=f'ptp_robot_{i}',
                output='screen',
                parameters=[{
                    'robot_id':       i,
                    'goal_x':         goal_x,   # goal inicial igual para todos
                    'goal_y':         goal_y,   # overrride via /robot_N/set_goal
                    'max_speed':      max_speed,
                    'safe_dist':      safe_dist,
                    'goal_tolerance': 0.05,
                    'heading_tol':    0.20,
                    'slowdown_dist':  0.50,
                    'nlos_prob':      0.05, 
                }]
            )
        )

    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('num_robots',    default_value='4'),
        DeclareLaunchArgument('layout_size',   default_value='1.0'),
        DeclareLaunchArgument('uwb_noise_std', default_value='0.05'),
        DeclareLaunchArgument('goal_x',        default_value='0.0'),
        DeclareLaunchArgument('goal_y',        default_value='0.0'),
        DeclareLaunchArgument('max_speed',     default_value='0.20'),
        DeclareLaunchArgument('safe_dist',     default_value='0.30'),
        OpaqueFunction(function=launch_setup),
    ])
