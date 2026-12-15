"""Planar lidar SLAM with optional GNSS position observations."""
import math
import os
from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from f1_mapping_bringup.configuration import antenna_tf_arguments, load_lidar_planar_transform, static_tf_arguments


def executable(directory, candidates):
    for name in candidates:
        if (directory / name).is_file() and os.access(directory / name, os.X_OK):
            return name
    raise RuntimeError(f"Cartographer executables missing: {candidates}; check ros2 pkg executables cartographer_ros")


def lidar_nodes(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    resolution = float(value("resolution"))
    if not math.isfinite(resolution) or resolution <= 0:
        raise ValueError("resolution must be a positive finite number in metres")
    if not value("scan_topic").startswith("/") or len(value("scan_topic")) < 2:
        raise ValueError("scan_topic must be an absolute ROS topic name")
    config_dir, basename = value("configuration_directory"), value("configuration_basename")
    use_rtk = value("use_rtk") == "true"
    use_heading = value("use_wt102_heading") == "true"
    mode = context.launch_configurations.get("water_mode", "legacy")
    outdoor = mode == "outdoor"
    if mode in ("indoor", "outdoor"):
        use_rtk, use_heading = outdoor, True
    radius = float(context.launch_configurations.get("no_echo_radius_m", "3.0"))
    if outdoor and (not .01 <= resolution <= .5 or not max(.1, resolution) <= radius <= 30):
        raise ValueError("outdoor resolution must be 0.01-0.5 m, radius 0.1-30 m and at least one cell")
    if not basename:
        basename = ("indoor_mapping.lua" if mode == "indoor" else
                    "rtk_mapping.lua" if use_rtk else "pavo2_2d.lua")
    if Path(basename).name != basename or not (Path(config_dir) / basename).is_file():
        raise ValueError("configuration_basename must name a Lua file in configuration_directory")
    mounting = None
    if value("publish_lidar_tf") == "true":
        mounting = load_lidar_planar_transform(value("lidar_extrinsics_file"))
    directory = Path(get_package_prefix("cartographer_ros")) / "lib" / "cartographer_ros"
    slam = executable(directory, ("cartographer_node",))
    grid = executable(directory, ("cartographer_occupancy_grid_node", "occupancy_grid_node"))
    parameters = [{"use_sim_time": value("use_sim_time") == "true"}]
    nodes = []
    if mounting is not None:
        nodes.append(Node(
            package="tf2_ros", executable="static_transform_publisher",
            name="base_to_lidar_planar", output="screen", parameters=parameters,
            arguments=static_tf_arguments("pavo2s_frame", mounting),
        ))
    if use_rtk or use_heading:
        fusion = [value("gnss_config"), *parameters]
        if use_rtk:
            fusion.append({"require_fixed_position": True})
    if use_heading and value("use_sim_time") != "true" and value("start_wt102_driver") == "true":
        nodes.append(Node(package="f1_wt102_driver", executable="wt102_uart", output="screen",
                          parameters=[{"port": value("wt102_port")}]))
    if use_rtk:
        nodes.append(Node(package="tf2_ros", executable="static_transform_publisher",
                          name="base_to_gnss_antenna", parameters=parameters,
                          arguments=antenna_tf_arguments(value("gnss_config"))))
    if use_rtk or use_heading:
        remaps = [("scan", value("scan_topic"))]
        if outdoor:
            remaps.append(("water_scan", value("scan_topic") + "/water"))
        nodes.append(Node(package="f1_mapping_bringup", executable="gnss_cartographer", name="cartographer_node",
                          output="screen", remappings=remaps, parameters=[*fusion, {
                              "configuration_directory": config_dir, "configuration_basename": basename,
                              "outdoor_mapping": outdoor, "water_resolution": resolution,
                              "no_echo_radius_m": radius,
                              "use_wt102_heading": use_heading, "use_rtk": use_rtk}]))
    else:
        nodes.append(Node(package="cartographer_ros", executable=slam, name="cartographer_node",
                          output="screen", parameters=parameters,
                          arguments=["-configuration_directory", config_dir, "-configuration_basename", basename],
                          remappings=[("scan", value("scan_topic"))]))
    if use_rtk:
        nodes.append(Node(package="f1_mapping_bringup", executable="gnss_positions", output="screen", parameters=fusion))
    nodes.append(Node(package="cartographer_ros", executable=grid, name="cartographer_occupancy_grid_node",
                      output="screen", parameters=parameters,
                      arguments=["-resolution", str(resolution), "-publish_period_sec", "1.0"]))
    if value("use_rviz") == "true":
        nodes.append(Node(package="rviz2", executable="rviz2", name="mapping_rviz",
                          output="screen", parameters=parameters,
                          arguments=["-d", value("rviz_config")]))
    return nodes


def generate_launch_description():
    share = get_package_share_directory("f1_mapping_bringup")
    return LaunchDescription([
        DeclareLaunchArgument("water_mode", default_value="legacy", choices=["legacy", "indoor", "outdoor"]),
        DeclareLaunchArgument("no_echo_radius_m", default_value="3.0"),
        DeclareLaunchArgument("scan_topic", default_value="/pavo2_scan"),
        DeclareLaunchArgument("configuration_directory", default_value=f"{share}/config"),
        DeclareLaunchArgument("configuration_basename", default_value="",
                              description="Optional custom Lua; fused configurations track gnss_ant1"),
        DeclareLaunchArgument("use_rtk", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("use_wt102_heading", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("start_wt102_driver", default_value="true", choices=["true", "false"],
                              description="Start UART reader for live mapping; disabled with use_sim_time"),
        DeclareLaunchArgument("wt102_port", default_value="/dev/ttyTHS1"),
        DeclareLaunchArgument("gnss_config", default_value=f"{share}/config/gnss_fusion.yaml"),
        DeclareLaunchArgument("lidar_extrinsics_file", default_value=f"{share}/config/lidar_planar.yaml"),
        DeclareLaunchArgument("publish_lidar_tf", default_value="true", choices=["true", "false"],
                             description="Publish planar base_link -> lidar TF; disable if already provided"),
        DeclareLaunchArgument("resolution", default_value="0.05"),
        DeclareLaunchArgument("rviz_config", default_value=f"{share}/rviz/mapping.rviz"),
        DeclareLaunchArgument("use_sim_time", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("use_rviz", default_value="false", choices=["true", "false"]),
        OpaqueFunction(function=lidar_nodes),
    ])
