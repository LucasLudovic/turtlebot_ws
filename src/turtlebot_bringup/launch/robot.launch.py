import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node, SetRemap
from launch_ros.parameter_descriptions import ParameterValue
from moveit_configs_utils import MoveItConfigsBuilder
from nav2_common.launch import RewrittenYaml

TARGET_OFFSET = 0.35
QUIET = ["--log-level", "warn"]


def share(package, *path):
    return os.path.join(get_package_share_directory(package), *path)


def number(value):
    return ParameterValue(value, value_type=float)


def generate_launch_description():
    bottle_x = LaunchConfiguration("bottle_x")
    bottle_y = LaunchConfiguration("bottle_y")
    cmd_vel = LaunchConfiguration("cmd_vel")

    arguments = [
        DeclareLaunchArgument(
            "bottle_x", description="Meters in front of the robot's start"
        ),
        DeclareLaunchArgument(
            "bottle_y", description="Meters to the left of the robot's start"
        ),
        DeclareLaunchArgument(
            "cmd_vel",
            default_value="/diff_drive_controller/cmd_vel",
            description="TwistStamped topic the robot listens to",
        ),
    ]

    moveit_config = (
        MoveItConfigsBuilder("turtlebot_arm", package_name="turtlebot_description")
        .robot_description("urdf/turtlebot_arm.urdf.xacro")
        .robot_description_semantic(
            mappings={"gripper_open": "-0.019", "gripper_close": "0.010"}
        )
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )

    steady_scan = Node(
        package="turtlebot_bringup",
        executable="steady_scan.py",
        output="screen",
    )

    move_group = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        parameters=[moveit_config.to_dict()],
        ros_arguments=QUIET,
        output="screen",
    )

    navigation = IncludeLaunchDescription(
        share("nav2_bringup", "launch", "bringup_launch.py"),
        launch_arguments={
            "slam": "True",
            "log_level": "warn",
            "use_sim_time": "False",
            "params_file": RewrittenYaml(
                source_file=share("turtlebot_bringup", "config", "nav2_params.yaml"),
                param_rewrites={"cmd_vel_out_topic": cmd_vel},
                convert_types=True,
            ),
        }.items(),
    )

    navigation = GroupAction([SetRemap("/scan", "/scan_steady"), navigation])

    rviz_config = share("turtlebot3_navigation2", "rviz", "tb3_navigation2.rviz")
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", rviz_config],
        ros_arguments=QUIET,
        output="screen",
    )

    grasp = Node(
        package="turtlebot_grasp",
        executable="grasp",
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            {"grasp_distance": 0.22, "side_offset": 0.01},
        ],
        remappings=[("cmd_vel", cmd_vel)],
        output="screen",
    )

    planner = Node(
        package="turtlebot_planner",
        executable="planner",
        parameters=[
            {
                "target_x": number(PythonExpression([bottle_x, f" - {TARGET_OFFSET}"])),
                "target_y": number(bottle_y),
                "spawn_x": 0.0,
                "spawn_y": 0.0,
            },
        ],
        output="screen",
    )

    return LaunchDescription(
        [
            *arguments,
            steady_scan,
            move_group,
            navigation,
            rviz,
            grasp,
            planner,
        ]
    )
