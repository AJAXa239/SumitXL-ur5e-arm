import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    pkg = get_package_share_directory('mobile_manip_description')
    nav2 = get_package_share_directory('nav2_bringup')

    map_file = os.path.join(pkg, 'maps', 'lab_map.yaml')
    params_file = os.path.join(pkg, 'config', 'nav2_params.yaml')

    # Map server + AMCL + planner + controller + behavior tree + collision monitor
    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2, 'launch', 'bringup_launch.py')),
        launch_arguments={
            'map': map_file,
            'params_file': params_file,
            'use_sim_time': 'true',
            'autostart': 'true',
            'slam': 'False',
        }.items(),
    )

    # Nav2's own RViz layout: Navigation 2 panel, 2D Pose Estimate and Nav2 Goal tools
    rviz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2, 'launch', 'rviz_launch.py')),
        launch_arguments={'use_sim_time': 'true'}.items(),
    )

    return LaunchDescription([bringup, rviz])
