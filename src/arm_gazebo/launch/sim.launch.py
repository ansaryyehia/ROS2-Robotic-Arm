import subprocess
import tempfile
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    desc_pkg = get_package_share_directory('arm_description')
    gz_pkg = get_package_share_directory('arm_gazebo')
    ros_gz_sim_pkg = get_package_share_directory('ros_gz_sim')

    urdf_path = os.path.join(desc_pkg, 'urdf', 'robotic_arm.urdf')
    rviz_config = os.path.join(desc_pkg, 'rviz', 'arm.rviz')
    world_path = os.path.join(gz_pkg, 'worlds', 'arm_world.sdf')
    bridge_config = os.path.join(gz_pkg, 'config', 'bridge.yaml')

    with open(urdf_path, 'r') as infp:
        robot_desc = infp.read()

    with tempfile.NamedTemporaryFile(
        suffix='.sdf', delete=False
    ) as sdf_file:
        sdf_path = sdf_file.name
        subprocess.run(
            ['ign', 'sdf', '-p', urdf_path],
            stdout=sdf_file,
            check=True
        )

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_pkg, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': f'-r {world_path}'}.items(),
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_desc,
            'use_sim_time': True,
        }],
    )

    spawn_arm = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-name', 'robotic_arm',
            '-file', sdf_path, '-world', 'arm_world',
            '-x', '0.0', '-y', '0.0', '-z', '0.0',
        ],
        output='screen',
    )

    gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge',
        output='screen',
        parameters=[{'config_file': bridge_config}],
    )

    rviz2 = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': True}],
    )

    return LaunchDescription([
        gz_sim,
        robot_state_publisher,
        spawn_arm,
        gz_bridge,
        rviz2,
    ])
