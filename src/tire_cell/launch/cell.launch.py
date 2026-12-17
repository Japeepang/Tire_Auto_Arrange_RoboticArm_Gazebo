import os
import tempfile
from ament_index_python.packages import get_package_prefix, get_package_share_path
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument as Arg,
    ExecuteProcess,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration as Opt
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from tire_cell.robot import robot_xml, planning
from tire_cell.world import generate


def generate_launch_description():
    pkg = get_package_share_path("tire_cell")
    path = (
        get_package_prefix("tire_cell") + "/lib:" + os.getenv("GZ_SIM_SYSTEM_PLUGIN_PATH", "")
    )
    def server(context):
        count = int(Opt("count").perform(context))
        world = generate(tempfile.mkdtemp(prefix="tire_cell_"), count)
        return [ExecuteProcess(cmd=["gz", "sim", "-r", "-s", world], output="screen")]

    robot = {
        "robot_description": ParameterValue(robot_xml(), value_type=str),
        "use_sim_time": True,
    }
    spawn = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=["-world", "cell", "-name", "panda", "-string", robot_xml(with_pivot=True)],
    )
    controllers = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "panda_arm_controller",
            "hand_controller",
            "--controller-manager-timeout",
            "90",
        ],
    )
    task = Node(
        package="tire_cell",
        executable="stack",
        output="screen",
        parameters=[{"mode": Opt("mode"), "count": Opt("count")}],
    )
    return LaunchDescription(
        [
            Arg("gui", default_value="true"),
            Arg("panel", default_value=Opt("gui")),
            Arg("mode", default_value="auto", choices=["manual", "auto"]),
            Arg("count", default_value="5", choices=["1", "2", "3", "4", "5"]),
            SetEnvironmentVariable("GZ_SIM_SYSTEM_PLUGIN_PATH", path),
            OpaqueFunction(function=server),
            ExecuteProcess(
                cmd=["gz", "sim", "-g", "--gui-config", str(pkg / "config/view.config")],
                cwd=os.getenv("CELL_ROOT", os.getcwd()),
                condition=IfCondition(Opt("gui")),
                output="screen",
            ),
            Node(
                package="ros_gz_bridge",
                executable="parameter_bridge",
                arguments=[
                    "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
                    "/tire_layout@std_msgs/msg/String]gz.msgs.StringMsg",
                    "/grip@std_msgs/msg/Int32]gz.msgs.Int32",
                    "/rack_count@std_msgs/msg/Int32[gz.msgs.Int32",
                    "/tires@std_msgs/msg/String[gz.msgs.StringMsg",
                    "/tire_tilt@std_msgs/msg/Float64[gz.msgs.Double",
                ],
            ),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                parameters=[robot],
            ),
            Node(
                package="moveit_ros_move_group",
                executable="move_group",
                parameters=[robot, planning()],
            ),
            RegisterEventHandler(OnProcessExit(target_action=controllers, on_exit=[task])),
            RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[controllers])),
            spawn,
            Node(package="tire_cell", executable="panel", condition=IfCondition(Opt("panel"))),
        ]
    )
