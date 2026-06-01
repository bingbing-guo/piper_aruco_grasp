# Copyright 2026 fkq

import ast
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterFile
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory
from moveit_configs_utils import MoveItConfigsBuilder
import os

_FROM_FILE = "__from_file__"


def _parse_list(context, name):
    return ast.literal_eval(LaunchConfiguration(name).perform(context))


def _parse_float(context, name):
    return float(LaunchConfiguration(name).perform(context))


def _maybe_override_str(context, params, launch_name, param_name=None):
    value = LaunchConfiguration(launch_name).perform(context)
    if value != _FROM_FILE:
        params[param_name or launch_name] = value


def _maybe_override_list(context, params, launch_name, param_name=None):
    value = LaunchConfiguration(launch_name).perform(context)
    if value != _FROM_FILE:
        params[param_name or launch_name] = ast.literal_eval(value)


def _maybe_override_float(context, params, launch_name, param_name=None):
    value = LaunchConfiguration(launch_name).perform(context)
    if value != _FROM_FILE:
        params[param_name or launch_name] = float(value)


def _maybe_override_bool(context, params, launch_name, param_name=None):
    value = LaunchConfiguration(launch_name).perform(context)
    if value != _FROM_FILE:
        params[param_name or launch_name] = value.lower() == "true"


def _build_moveit_parameters(context):
    tcp_offset = _parse_list(context, "tcp_offset")
    arm_type = LaunchConfiguration("arm_type").perform(context)
    effector_type = LaunchConfiguration("effector_type").perform(context)

    moveit_config = (
        MoveItConfigsBuilder("agx_arm", package_name="agx_arm_moveit")
        .robot_description(
            file_path="config/agx_arm.urdf.xacro",
            mappings={
                "arm_type": arm_type,
                "effector_type": effector_type,
                "revo2_type": "left",
                "tcp_offset_xyz": f"{tcp_offset[0]} {tcp_offset[1]} {tcp_offset[2]}",
                "tcp_offset_rpy": f"{tcp_offset[3]} {tcp_offset[4]} {tcp_offset[5]}",
            },
        )
        .robot_description_semantic(
            file_path="config/agx_arm.srdf.xacro",
            mappings={
                "arm_type": arm_type,
                "effector_type": effector_type,
                "revo2_type": "left",
            },
        )
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .joint_limits(file_path="config/joint_limits.yaml")
        .to_moveit_configs()
    )
    return [
        moveit_config.robot_description,
        moveit_config.robot_description_semantic,
        moveit_config.robot_description_kinematics,
        moveit_config.joint_limits,
    ]


def _launch_setup(context, *args, **kwargs):
    agx_launch = os.path.join(
        get_package_share_directory("agx_arm_ctrl"),
        "launch",
        "start_single_agx_arm_moveit.launch.py",
    )

    actions = []
    if LaunchConfiguration("bringup_arm").perform(context) == "true":
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(agx_launch),
                launch_arguments={
                    "can_port": LaunchConfiguration("can_port"),
                    "arm_type": LaunchConfiguration("arm_type"),
                    "effector_type": LaunchConfiguration("effector_type"),
                    "follow": LaunchConfiguration("follow"),
                    "namespace": LaunchConfiguration("namespace"),
                    "speed_percent": LaunchConfiguration("speed_percent"),
                    "auto_enable": LaunchConfiguration("auto_enable"),
                    "tcp_offset": LaunchConfiguration("tcp_offset"),
                    "publish_gripper_joint": "false",
                }.items(),
            )
        )

    actions.append(
        Node(
            package="piper_aruco_grasp",
            executable="aruco_grasp_executor_node",
            output="screen",
            parameters=[
                ParameterFile(
                    LaunchConfiguration("params_file"),
                    allow_substs=True,
                ),
                *_build_moveit_parameters(context),
                (lambda params: (
                    _maybe_override_str(context, params, "handeye_config_path"),
                    _maybe_override_str(context, params, "color_topic"),
                    _maybe_override_str(context, params, "color_camera_info_topic"),
                    _maybe_override_str(context, params, "depth_topic"),
                    _maybe_override_str(context, params, "depth_camera_info_topic"),
                    _maybe_override_str(context, params, "depth_to_color_extrinsics_topic"),
                    _maybe_override_bool(context, params, "depth_registered_to_color"),
                    _maybe_override_str(context, params, "control_joint_topic"),
                    _maybe_override_str(context, params, "feedback_joint_states_topic"),
                    _maybe_override_str(context, params, "base_scan_joint_command_topic"),
                    _maybe_override_str(context, params, "feedback_tcp_pose_topic"),
                    _maybe_override_str(context, params, "feedback_gripper_status_topic"),
                    _maybe_override_str(context, params, "base_frame"),
                    _maybe_override_str(context, params, "flange_frame"),
                    _maybe_override_str(context, params, "camera_frame"),
                    _maybe_override_str(context, params, "depth_camera_frame"),
                    _maybe_override_str(context, params, "move_group_name"),
                    _maybe_override_str(context, params, "ee_link"),
                    _maybe_override_list(context, params, "observation_pose"),
                    _maybe_override_float(context, params, "table_height"),
                    _maybe_override_list(context, params, "workspace_min"),
                    _maybe_override_list(context, params, "workspace_max"),
                    _maybe_override_list(context, params, "table_size"),
                    _maybe_override_float(context, params, "depth_min"),
                    _maybe_override_float(context, params, "depth_max"),
                    _maybe_override_float(context, params, "grasp_surface_offset_m"),
                    _maybe_override_str(context, params, "gripper_trajectory_topic"),
                    _maybe_override_bool(context, params, "enable_base_scan"),
                    _maybe_override_str(context, params, "base_scan_joint_name"),
                    _maybe_override_float(context, params, "base_scan_min_rad"),
                    _maybe_override_float(context, params, "base_scan_max_rad"),
                    _maybe_override_float(context, params, "base_scan_step_rad"),
                    _maybe_override_float(context, params, "base_scan_initial_direction"),
                    _maybe_override_float(context, params, "base_scan_command_interval_s"),
                    _maybe_override_float(context, params, "base_scan_settle_s"),
                    _maybe_override_float(context, params, "base_scan_wait_timeout_s"),
                    params
                )[-1])({}),
            ],
            remappings=[
                ("joint_states", "aruco_grasp_executor/fresh_joint_states"),
            ],
        )
    )
    return actions


def generate_launch_description():
    default_params_file = PathJoinSubstitution(
        [FindPackageShare("piper_aruco_grasp"), "config", "piper_real_hw.yaml"]
    )

    return LaunchDescription([
        DeclareLaunchArgument("bringup_arm", default_value="false"),
        DeclareLaunchArgument("can_port", default_value="can0"),
        DeclareLaunchArgument("namespace", default_value=""),
        DeclareLaunchArgument("arm_type", default_value="piper"),
        DeclareLaunchArgument("effector_type", default_value="agx_gripper"),
        DeclareLaunchArgument("follow", default_value="true"),
        DeclareLaunchArgument("auto_enable", default_value="true"),
        DeclareLaunchArgument("speed_percent", default_value="100"),
        DeclareLaunchArgument(
            "tcp_offset",
            default_value="[0.0, 0.0, 0.08, 0.0, 0.0, 0.0]"),
        DeclareLaunchArgument("params_file", default_value=default_params_file),
        DeclareLaunchArgument(
            "handeye_config_path",
            default_value=_FROM_FILE),
        DeclareLaunchArgument(
            "color_topic",
            default_value=_FROM_FILE),
        DeclareLaunchArgument(
            "color_camera_info_topic",
            default_value=_FROM_FILE),
        DeclareLaunchArgument(
            "depth_topic",
            default_value=_FROM_FILE),
        DeclareLaunchArgument(
            "depth_camera_info_topic",
            default_value=_FROM_FILE),
        DeclareLaunchArgument(
            "depth_to_color_extrinsics_topic",
            default_value=_FROM_FILE),
        DeclareLaunchArgument(
            "depth_registered_to_color",
            default_value=_FROM_FILE),
        DeclareLaunchArgument(
            "control_joint_topic",
            default_value=_FROM_FILE),
        DeclareLaunchArgument(
            "feedback_joint_states_topic",
            default_value=_FROM_FILE),
        DeclareLaunchArgument(
            "base_scan_joint_command_topic",
            default_value=_FROM_FILE),
        DeclareLaunchArgument(
            "feedback_tcp_pose_topic",
            default_value=_FROM_FILE),
        DeclareLaunchArgument(
            "feedback_gripper_status_topic",
            default_value=_FROM_FILE),
        DeclareLaunchArgument("base_frame", default_value=_FROM_FILE),
        DeclareLaunchArgument("flange_frame", default_value=_FROM_FILE),
        DeclareLaunchArgument(
            "camera_frame",
            default_value=_FROM_FILE),
        DeclareLaunchArgument(
            "depth_camera_frame",
            default_value=_FROM_FILE),
        DeclareLaunchArgument("move_group_name", default_value=_FROM_FILE),
        DeclareLaunchArgument("ee_link", default_value=_FROM_FILE),
        DeclareLaunchArgument(
            "observation_pose",
            default_value=_FROM_FILE),
        DeclareLaunchArgument("table_height", default_value=_FROM_FILE),
        DeclareLaunchArgument("workspace_min", default_value=_FROM_FILE),
        DeclareLaunchArgument("workspace_max", default_value=_FROM_FILE),
        DeclareLaunchArgument("table_size", default_value=_FROM_FILE),
        DeclareLaunchArgument("depth_min", default_value=_FROM_FILE),
        DeclareLaunchArgument("depth_max", default_value=_FROM_FILE),
        DeclareLaunchArgument("grasp_surface_offset_m", default_value=_FROM_FILE),
        DeclareLaunchArgument("gripper_trajectory_topic", default_value=_FROM_FILE),
        DeclareLaunchArgument("enable_base_scan", default_value=_FROM_FILE),
        DeclareLaunchArgument("base_scan_joint_name", default_value=_FROM_FILE),
        DeclareLaunchArgument("base_scan_min_rad", default_value=_FROM_FILE),
        DeclareLaunchArgument("base_scan_max_rad", default_value=_FROM_FILE),
        DeclareLaunchArgument("base_scan_step_rad", default_value=_FROM_FILE),
        DeclareLaunchArgument("base_scan_initial_direction", default_value=_FROM_FILE),
        DeclareLaunchArgument("base_scan_command_interval_s", default_value=_FROM_FILE),
        DeclareLaunchArgument("base_scan_settle_s", default_value=_FROM_FILE),
        DeclareLaunchArgument("base_scan_wait_timeout_s", default_value=_FROM_FILE),
        OpaqueFunction(function=_launch_setup),
    ])
