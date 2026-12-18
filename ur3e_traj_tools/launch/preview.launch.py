"""Preview a CSV trajectory in RViz: UR3e model + tool path. Nothing is sent to any robot.

    ros2 launch ur3e_traj_tools preview.launch.py csv:=alice.csv
    ros2 launch ur3e_traj_tools preview.launch.py csv:=alice.csv speed:=0.5 loop:=false

Stop your simulation first: it publishes /joint_states too.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    csv = LaunchConfiguration('csv')
    # The UR3e model from the official ur_description package.
    urdf = Command(['xacro ', PathJoinSubstitution([FindPackageShare('ur_description'), 'urdf', 'ur.urdf.xacro']),
                    ' ur_type:=ur3e name:=ur3e'])
    return LaunchDescription([
        DeclareLaunchArgument('csv', description='CSV trajectory file (from bag_to_csv)'),
        DeclareLaunchArgument('speed', default_value='1.0', description='0.5 = half speed'),
        DeclareLaunchArgument('loop', default_value='true', description='start again at the end'),
        # Joint angles -> the robot's frames (TF), for RViz.
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': ParameterValue(urdf, value_type=str)}]),
        # CSV -> joint angles over time, and the tool path.
        Node(package='ur3e_traj_tools', executable='preview_trajectory', output='screen',
             parameters=[{'file': csv,
                          'speed': ParameterValue(LaunchConfiguration('speed'), value_type=float),
                          'loop': ParameterValue(LaunchConfiguration('loop'), value_type=bool)}]),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', PathJoinSubstitution([FindPackageShare('ur3e_traj_tools'), 'rviz', 'preview.rviz'])]),
    ])
