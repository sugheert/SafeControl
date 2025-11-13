from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory

import os
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

from launch.event_handlers import OnProcessStart



def generate_launch_description():

    moveit_config = (
        MoveItConfigsBuilder("custom_robot", package_name="ur5_lidar_moveit_config")
        .robot_description(file_path="config/ur.urdf.xacro")
        .robot_description_semantic(file_path="config/ur.srdf")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .planning_scene_monitor(
            publish_robot_description= True, publish_robot_description_semantic=True, publish_planning_scene=False, publish_state_updates=False, publish_geometry_updates=False
        )
        .planning_pipelines(
            pipelines=["ompl", "chomp", "pilz_industrial_motion_planner"]
        )
        .to_moveit_configs()
    )

    use_sim_time={"use_sim_time": True}
    config_dict = moveit_config.to_dict()
    config_dict.update(use_sim_time)

    ld = LaunchDescription()

    ur5_launch_file = os.path.join(
        get_package_share_directory('ur5_lidar_sim'), 'launch', 'spawn_ur5_lidar_gazebo_robot_moveit_config_urdf.launch.py'
    )

    ur5_lidar_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(ur5_launch_file),
        launch_arguments={}.items()
    )

    tutorial_node = Node(
        package="ur5_lidar_sim",
        # executable="test_move_group_integ",
        executable="test_action_server",
        # executable="test_manip",
        output="screen",
        parameters=[
            config_dict
        ],
    )

    test_manip_node = Node(
        package="ur5_lidar_sim",
        executable="test_manip",
        output="screen",
        # parameters=[
        #     moveit_config.robot_description,
        #     moveit_config.robot_description_semantic,
        #     moveit_config.robot_description_kinematics,
        #     {"use_sim_time": True},
        # ],
        parameters=[config_dict],

    )

    ld.add_action(ur5_lidar_launch)
    # ld.add_action(tutorial_node)
    ld.add_action(test_manip_node)
    return ld
