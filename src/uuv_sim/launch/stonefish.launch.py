"""Start the Stonefish simulator with the UTUX UUV scenario.

    ros2 launch uuv_sim stonefish.launch.py                 # with GUI
    ros2 launch uuv_sim stonefish.launch.py graphics:=false # headless (stonefish_simulator_nogpu)

Parameters required by stonefish_simulator.md: scenario file, simulation rate, graphics on/off.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('uuv_sim')

    data = LaunchConfiguration('simulation_data')
    scenario = LaunchConfiguration('scenario')
    rate = LaunchConfiguration('simulation_rate')
    graphics = LaunchConfiguration('graphics')
    res_x = LaunchConfiguration('window_res_x')
    res_y = LaunchConfiguration('window_res_y')
    quality = LaunchConfiguration('rendering_quality')

    args = [
        # Mesh paths in the .scn are relative to this directory.
        DeclareLaunchArgument('simulation_data', default_value=share),
        DeclareLaunchArgument('scenario', default_value=os.path.join(share, 'scenarios', 'uuv.scn')),
        DeclareLaunchArgument('simulation_rate', default_value='100.0'),
        DeclareLaunchArgument('graphics', default_value='true'),
        DeclareLaunchArgument('window_res_x', default_value='1280'),
        DeclareLaunchArgument('window_res_y', default_value='720'),
        DeclareLaunchArgument('rendering_quality', default_value='low'),
    ]

    gui = Node(
        package='stonefish_ros2',
        executable='stonefish_simulator',
        name='stonefish_simulator',
        arguments=[data, scenario, rate, res_x, res_y, quality],
        output='screen',
        condition=IfCondition(graphics),
    )

    headless = Node(
        package='stonefish_ros2',
        executable='stonefish_simulator_nogpu',
        name='stonefish_simulator',
        arguments=[data, scenario, rate],
        output='screen',
        condition=UnlessCondition(graphics),
    )

    return LaunchDescription(args + [gui, headless])
