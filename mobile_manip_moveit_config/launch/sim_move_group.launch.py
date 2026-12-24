import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    # Same robot description as the Gazebo simulation, so MoveIt and the sim never disagree
    xacro_path = os.path.join(
        get_package_share_directory('mobile_manip_description'), 'urdf', 'mobile_manip.urdf.xacro')

    moveit_config = (
        MoveItConfigsBuilder('mobile_manip', package_name='mobile_manip_moveit_config')
        .robot_description(file_path=xacro_path)
        .robot_description_semantic(file_path='config/mobile_manip.srdf')
        .robot_description_kinematics(file_path='config/kinematics.yaml')
        .joint_limits(file_path='config/joint_limits.yaml')
        .trajectory_execution(file_path='config/moveit_controllers.yaml')
        .planning_pipelines(pipelines=['ompl'])
        .to_moveit_configs()
    )
    use_sim_time = {'use_sim_time': True}

    move_group = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        output='screen',
        parameters=[moveit_config.to_dict(), use_sim_time],
    )

    rviz_config = os.path.join(
        get_package_share_directory('mobile_manip_moveit_config'), 'config', 'moveit.rviz')
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2_moveit',
        output='log',
        arguments=['-d', rviz_config],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.planning_pipelines,
            moveit_config.joint_limits,
            use_sim_time,
        ],
    )

    return LaunchDescription([move_group, rviz])
