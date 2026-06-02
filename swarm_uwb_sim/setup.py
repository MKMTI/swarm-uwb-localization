from setuptools import setup
from glob import glob
import os

package_name = 'swarm_uwb_sim'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name, f'{package_name}.algorithms'],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
            glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'),
            glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='dev',
    maintainer_email='dev@example.com',
    description='UWB swarm localisation + navigation simulator',
    license='MIT',
    entry_points={
        'console_scripts': [
            # ── Simulação base ─────────────────────────────────────────────
            'uwb_simulator           = swarm_uwb_sim.uwb_simulator:main',
            'sensor_simulator        = swarm_uwb_sim.sensor_simulator:main',
            'relative_localizer      = swarm_uwb_sim.relative_localizer:main',
            'robot_motion_simulator  = swarm_uwb_sim.robot_motion_simulator:main',
            'robot_spawner           = swarm_uwb_sim.robot_spawner:main',
            'swarm_visualizer        = swarm_uwb_sim.swarm_visualizer:main',
            # ── Algoritmos de navegação swarm ──────────────────────────────
            'flocking_controller     = swarm_uwb_sim.algorithms.flocking_controller:main',
            'potential_field_controller = swarm_uwb_sim.algorithms.potential_field_controller:main',
            'formation_controller    = swarm_uwb_sim.algorithms.formation_controller:main',
            'swarm_manager           = swarm_uwb_sim.algorithms.swarm_manager:main',
            'point_to_point_controller = swarm_uwb_sim.point_to_point_controller:main',
            'swap_positions          = swarm_uwb_sim.swap_positions:main',
            'swap_loop = swarm_uwb_sim.swap_loop:main',
        ],
    },
)
