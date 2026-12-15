"""Owned child mode: any child exit shuts down the entire mode."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node
from operator_gateway.task_catalog import TASK_CONFIGS, config_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def nodes(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)
    if value("mode") == "mapping":
        package, filename = "f1_mapping_bringup", "lidar_mapping.launch.py"
        arguments = {key: value(key) for key in ("scan_topic", "publish_lidar_tf", "use_rtk", "resolution", "use_wt102_heading", "wt102_port")}
        arguments.update(water_mode=value("water_mode"), no_echo_radius_m=value("no_echo_radius_m"),
                         start_wt102_driver=value("start_wt102_driver"))
    elif value("mode") == "fixed_map":
        package, filename = "f1_localization", "localization.launch.py"
        arguments = {key: value(key) for key in ("map", "scan_topic", "publish_lidar_tf", "use_rtk",
                                                  "use_wt102_heading", "wt102_port", "localization_config")}
        arguments.update(cleaning_prefix="f1_localization", start_trajectory="false",
                         start_wt102_driver=value("start_wt102_driver"))
    elif value("mode") in TASK_CONFIGS:
        kind = value("mode")
        argument, package, _ = TASK_CONFIGS[kind]
        config = config_path(kind, value(argument))
        if kind == "area_patrol":
            return [Node(package=package, executable="area_patrol", output="screen",
                         parameters=[config, {"map": value("map"), "output_enabled": value("output_enabled") == "true"}])]
        filename = "l_cleaning.launch.py" if kind == "l" else "pool_cleaning.launch.py"
        arguments = dict(config=config, map=value("map"), output_enabled=value("output_enabled"),
                         scan_topic=value("scan_topic"), localization_status_topic="/f1_localization/localization_status")
    else:
        package, filename = "f1_operator_gateway", "operator_bringup.launch.py"
        arguments = {key: value(key) for key in ("map", "scan_topic", "publish_lidar_tf", "use_rtk", "use_wt102_heading", "wt102_port", "output_enabled")}
        arguments.update(start_bridge="false", start_gateway="false")
        for key in ("rectangle_config", "l_config", "patrol_config", "localization_config"):
            if value(key):
                arguments[key] = value(key)
    return [IncludeLaunchDescription(PythonLaunchDescriptionSource(str(
        Path(get_package_share_directory(package)) / "launch" / filename)), launch_arguments=arguments.items())]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("mode", choices=["mapping", "localization", "fixed_map", *TASK_CONFIGS]),
        *[DeclareLaunchArgument(name, default_value=value) for name, value in dict(
            map="", scan_topic="/pavo2_scan", publish_lidar_tf="true", use_rtk="true", output_enabled="false",
            water_mode="legacy", no_echo_radius_m="3.0", start_wt102_driver="true",
            use_wt102_heading="false", wt102_port="/dev/ttyTHS1", resolution="0.05", rectangle_config="", l_config="", patrol_config="", localization_config="").items()],
        RegisterEventHandler(OnProcessExit(on_exit=[EmitEvent(event=Shutdown(reason="owned mode process exited"))])),
        OpaqueFunction(function=nodes),
    ])
