import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

SPAWN_X = -2.0
SPAWN_Y = -0.5
TARGET_X = 2.0
TARGET_Y = 0.5


def generate_launch_description():
    gazebo_dir = get_package_share_directory("turtlebot3_gazebo")
    nav2_dir = get_package_share_directory("nav2_bringup")
    tb3_nav_dir = get_package_share_directory("turtlebot3_navigation2")
    bringup_dir = get_package_share_directory("turtlebot_bringup")

    model = SetEnvironmentVariable("TURTLEBOT3_MODEL", "waffle_pi")

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_dir, "launch", "turtlebot3_world.launch.py")
        ),
        launch_arguments={"x_pose": str(SPAWN_X), "y_pose": str(SPAWN_Y)}.items(),
    )

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_dir, "launch", "bringup_launch.py")
        ),
        launch_arguments={
            "slam": "True",
            "use_sim_time": "True",
            "params_file": os.path.join(bringup_dir, "config", "nav2_params.yaml"),
        }.items(),
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", os.path.join(tb3_nav_dir, "rviz", "tb3_navigation2.rviz")],
        parameters=[{"use_sim_time": True}],
        output="screen",
    )

    planner = Node(
        package="turtlebot_planner",
        executable="planner",
        parameters=[
            {
                "use_sim_time": True,
                "target_x": TARGET_X,
                "target_y": TARGET_Y,
                "spawn_x": SPAWN_X,
                "spawn_y": SPAWN_Y,
            }
        ],
        output="screen",
    )

    return LaunchDescription([model, gazebo, navigation, rviz, planner])
