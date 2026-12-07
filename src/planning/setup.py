from glob import glob

from setuptools import find_packages, setup

package_name = 'planning'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='106a-final-project team',
    maintainer_email='todo@example.com',
    description='Button localization and pressing on the UR7e',
    license='TODO',
    entry_points={
        'console_scripts': [
            'press = planning.press_node:main',
            'play = planning.play_node:main',
            'localizer = planning.button_localizer:main',
            'color_detector = planning.color_detector:main',
            'calibrate_colors = planning.calibrate_colors:main',
            'aruco_detector = planning.aruco_detector:main',
            'tf = planning.static_tf_transform:main',
            'planning_scene_obstacles = planning.planning_scene_obstacles:main',
        ],
    },
)
