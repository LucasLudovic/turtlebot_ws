import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, IncludeLaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

SPAWN_X = -2.0
SPAWN_Y = -0.5
TARGET_X = 2.0
TARGET_Y = 0.5
BOTTLE_X = 1.9
BOTTLE_Y = -0.7

SIM_TIME = {"use_sim_time": True}
QUIET = ["--log-level", "warn"]


def share(package, *path):
    return os.path.join(get_package_share_directory(package), *path)


def spawn(name, x, y, z, *source):
    return Node(
        package="ros_gz_sim",
        executable="create",
        arguments=["-name", name, "-x", str(x), "-y", str(y), "-z", str(z), *source],
        ros_arguments=QUIET,
        output="screen",
    )


def generate_launch_description():
    moveit_config = (
        MoveItConfigsBuilder("turtlebot_arm", package_name="turtlebot_description")
        .robot_description("urdf/turtlebot_arm.urdf.xacro")
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )

    resources = AppendEnvironmentVariable(
        "GZ_SIM_RESOURCE_PATH",
        os.pathsep.join(
            [
                share("turtlebot3_gazebo", "models"),
                share("turtlebot3_description", ".."),
                share("open_manipulator_description", ".."),
            ]
        ),
    )

    gazebo = IncludeLaunchDescription(
        share("ros_gz_sim", "launch", "gz_sim.launch.py"),
        launch_arguments={
            "gz_args": "-r -v2 "
            + share("turtlebot3_gazebo", "worlds", "turtlebot3_world.world"),
            "on_exit_shutdown": "true",
        }.items(),
    )

    robot = spawn("turtlebot", SPAWN_X, SPAWN_Y, 0.01, "-topic", "robot_description")

    bottle_model = share("turtlebot_bringup", "models", "bottle", "model.sdf")
    bottle = spawn("bottle", BOTTLE_X, BOTTLE_Y, 0.0, "-file", bottle_model)

    bridge_config = share(
        "turtlebot3_gazebo", "params", "turtlebot3_waffle_pi_bridge.yaml"
    )
    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        parameters=[{"config_file": bridge_config}],
        ros_arguments=QUIET,
        output="screen",
    )

    image_bridge = Node(
        package="ros_gz_image",
        executable="image_bridge",
        arguments=["/camera/image_raw"],
        ros_arguments=QUIET,
        output="screen",
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[moveit_config.robot_description, SIM_TIME],
        ros_arguments=QUIET,
        output="screen",
    )

    controllers = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "arm_controller", "gripper_controller"],
        ros_arguments=QUIET,
        output="screen",
    )

    move_group = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        parameters=[moveit_config.to_dict(), SIM_TIME],
        ros_arguments=QUIET,
        output="screen",
    )

    navigation = IncludeLaunchDescription(
        share("nav2_bringup", "launch", "bringup_launch.py"),
        launch_arguments={
            "slam": "True",
            "log_level": "warn",
            "use_sim_time": "True",
            "params_file": share("turtlebot_bringup", "config", "nav2_params.yaml"),
        }.items(),
    )

    rviz_config = share("turtlebot3_navigation2", "rviz", "tb3_navigation2.rviz")
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", rviz_config],
        parameters=[SIM_TIME],
        ros_arguments=QUIET,
        output="screen",
    )

    grasp = Node(
        package="turtlebot_grasp",
        executable="grasp",
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            SIM_TIME,
        ],
        output="screen",
    )

    planner = Node(
        package="turtlebot_planner",
        executable="planner",
        parameters=[
            SIM_TIME,
            {
                "target_x": TARGET_X,
                "target_y": TARGET_Y,
                "spawn_x": SPAWN_X,
                "spawn_y": SPAWN_Y,
            },
        ],
        output="screen",
    )

    return LaunchDescription(
        [
            resources,
            gazebo,
            robot,
            bottle,
            bridge,
            image_bridge,
            robot_state_publisher,
            controllers,
            move_group,
            navigation,
            rviz,
            grasp,
            planner,
        ]
    )
