"""베이스 시퀀스 노드를 시작한다. launch만 실행해도 주행을 시작하지는 않는다."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from coop_carry_bringup.model_factory import share


def setup(context):
    mode = LaunchConfiguration("mode").perform(context)
    control = LaunchConfiguration("control_mode").perform(context)
    config = share("coop_carry_bringup") / "config"
    params = [str(config / "base_move.yaml"), {"mode": mode}]
    if control != "legacy":
        params.extend(
            [
                str(config / "base_cooperative.yaml"),
                {
                    "control_mode": control,
                    "trace_path": LaunchConfiguration("trace_path").perform(context),
                },
            ]
        )
        override = LaunchConfiguration("params").perform(context)
        if override:
            params.insert(-1, override)
    return [
        Node(
            package="coop_carry_bringup",
            executable="base_move_node" if control == "legacy" else "cooperative_node",
            name="carry_base_move",
            output="screen",
            parameters=params,
        )
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("mode", default_value="swerve"),
            DeclareLaunchArgument(
                "control_mode",
                default_value="legacy",
                choices=["legacy", "open_loop", "tangent", "closed_loop"],
            ),
            DeclareLaunchArgument("trace_path", default_value=""),
            DeclareLaunchArgument("params", default_value=""),
            OpaqueFunction(function=setup),
        ]
    )
