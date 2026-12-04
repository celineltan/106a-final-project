from setuptools import find_packages, setup

package_name = 'perception'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='106a-final-project team',
    maintainer_email='todo@example.com',
    description='Finger gesture sensing',
    license='TODO',
    entry_points={
        'console_scripts': [
            'gesture = perception.gesture_node:main',
            'keyboard = perception.keyboard_node:main',
            'sequence = perception.sequence_node:main',
        ],
    },
)
