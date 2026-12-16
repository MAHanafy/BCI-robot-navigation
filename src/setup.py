import os
from glob import glob
from setuptools import setup, find_packages

package_name = 'tiago_bci_experiment'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name] if os.path.exists('resource/' + package_name) else []),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config', 'maps'), glob('config/maps/*')),
        (os.path.join('share', package_name, 'config', 'keepout_masks'), glob('config/keepout_masks/*')),
        (os.path.join('share', package_name, 'config', 'nav_overrides'), glob('config/nav_overrides/*')),
        (os.path.join('share', package_name, 'config', 'waypoints'), glob('config/waypoints/*')),
        (os.path.join('share', package_name, 'protocols'), glob('protocols/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='University of Louisville Robotics',
    maintainer_email='144626464+huntergrieser@users.noreply.github.com',
    description='TIAGo Nav2 Virtual-Corridor Keepout and BCI Experiment Coordinator for Simulation and Physical Testing',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'experiment_coordinator = tiago_bci_experiment.experiment_coordinator:main',
            'bci_decision_publisher = tiago_bci_experiment.bci_decision_publisher:main',
            'keyboard_teleop_input = tiago_bci_experiment.keyboard_teleop_input:main',
            'mask_generator = tiago_bci_experiment.mask_generator:main',
        ],
    },
)
