import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'vlm_robot_agent'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='maintainer',
    maintainer_email='user@example.com',
    description='ROS 2 Humble embodied mobile robot agent powered by cloud VLM/LLM and Nav2.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'agent_node = vlm_robot_agent.agent_node:main',
        ],
    },
)
