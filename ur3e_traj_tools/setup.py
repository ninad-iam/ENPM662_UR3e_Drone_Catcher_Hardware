from glob import glob

from setuptools import setup

package_name = 'ur3e_traj_tools'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/rviz', glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={
        'console_scripts': [
            'bag_to_csv = ur3e_traj_tools.bag_to_csv:main',
            'preview_trajectory = ur3e_traj_tools.preview_trajectory:main',
            'play_trajectory = ur3e_traj_tools.play_trajectory:main',
        ],
    },
)
