// Copyright 2026 fkq

#include "piper_aruco_grasp/aruco_grasp_executor.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <limits>
#include <sstream>

#include <Eigen/SVD>
#include <cv_bridge/cv_bridge.h>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <moveit_msgs/msg/collision_object.hpp>
#include <moveit_msgs/msg/constraints.hpp>
#include <moveit_msgs/msg/robot_state.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <nlohmann/json.hpp>

namespace piper_aruco_grasp
{

namespace
{

constexpr double kDepthUnitMillimeters = 0.001;

Eigen::Isometry3d rotate_pose_about_local_z(
  const Eigen::Isometry3d & pose,
  double angle_rad)
{
  Eigen::Isometry3d rotated = pose;
  rotated.linear() =
    pose.linear() * Eigen::AngleAxisd(angle_rad, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  return rotated;
}

double orientation_error_rad(
  const Eigen::Matrix3d & expected,
  const Eigen::Matrix3d & actual)
{
  const Eigen::Matrix3d delta = expected.transpose() * actual;
  return Eigen::AngleAxisd(delta).angle();
}

std::optional<PoseComputationResult> build_current_orientation_fallback_poses(
  const DetectedCandidate & candidate,
  const Eigen::Isometry3d & current_tcp_pose,
  double pregrasp_offset_m,
  double grasp_surface_offset_m,
  double lift_distance_m)
{
  const Eigen::Vector3d tool_z = current_tcp_pose.linear().col(2).normalized();
  const Eigen::Vector3d desired_approach = -candidate.normal_base.normalized();
  if (tool_z.dot(desired_approach) < 0.5) {
    return std::nullopt;
  }

  PoseComputationResult result;
  result.success = true;
  result.grasp_pose = current_tcp_pose;
  result.pregrasp_pose = current_tcp_pose;
  result.lift_pose = current_tcp_pose;

  result.grasp_pose.translation() =
    candidate.center_base - tool_z * grasp_surface_offset_m;
  result.pregrasp_pose.translation() =
    candidate.center_base - tool_z * pregrasp_offset_m;
  result.lift_pose.translation() =
    result.grasp_pose.translation() + Eigen::Vector3d::UnitZ() * lift_distance_m;
  return result;
}

Eigen::Vector3d vector_from_param(const std::vector<double> & values, const std::string & name)
{
  if (values.size() != 3) {
    throw std::runtime_error(name + " must contain 3 elements");
  }
  return Eigen::Vector3d(values[0], values[1], values[2]);
}

Eigen::Isometry3d pose_from_xyzrpy(const std::vector<double> & values)
{
  if (values.size() != 6) {
    throw std::runtime_error("pose must contain 6 elements");
  }

  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.translation() = Eigen::Vector3d(values[0], values[1], values[2]);
  pose.linear() =
    (Eigen::AngleAxisd(values[5], Eigen::Vector3d::UnitZ()) *
    Eigen::AngleAxisd(values[4], Eigen::Vector3d::UnitY()) *
    Eigen::AngleAxisd(values[3], Eigen::Vector3d::UnitX())).toRotationMatrix();
  return pose;
}

Eigen::Isometry3d extrinsics_msg_to_transform(
  const orbbec_camera_msgs::msg::Extrinsics & extrinsics)
{
  Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
  Eigen::Matrix3d rotation;
  for (int row = 0; row < 3; ++row) {
    for (int col = 0; col < 3; ++col) {
      rotation(row, col) = extrinsics.rotation[row * 3 + col];
    }
  }
  transform.linear() = rotation;
  transform.translation() = Eigen::Vector3d(
    extrinsics.translation[0],
    extrinsics.translation[1],
    extrinsics.translation[2]);
  return transform;
}

double read_depth_meters(const cv::Mat & depth_image, int u, int v)
{
  if (u < 0 || v < 0 || u >= depth_image.cols || v >= depth_image.rows) {
    return 0.0;
  }

  if (depth_image.type() == CV_16UC1) {
    return static_cast<double>(depth_image.at<std::uint16_t>(v, u)) * kDepthUnitMillimeters;
  }
  if (depth_image.type() == CV_32FC1) {
    return static_cast<double>(depth_image.at<float>(v, u));
  }
  return 0.0;
}

}  // namespace

ArucoGraspExecutor::ArucoGraspExecutor(const rclcpp::NodeOptions & options)
: Node("aruco_grasp_executor", options),
  dictionary_(cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50)),
  detector_params_(cv::aruco::DetectorParameters::create()),
  tf_buffer_(std::make_shared<tf2_ros::Buffer>(this->get_clock())),
  tf_listener_(std::make_shared<tf2_ros::TransformListener>(*tf_buffer_)),
  static_tf_broadcaster_(std::make_shared<tf2_ros::StaticTransformBroadcaster>(this))
{
  declare_and_load_parameters();
  validate_parameters();

  handeye_ = load_handeye_transform(params_.handeye_config_path);
  publish_handeye_static_tf();
  setup_ros_interfaces();
}

void ArucoGraspExecutor::initialize()
{
  initialize_moveit();
}

void ArucoGraspExecutor::declare_and_load_parameters()
{
  this->declare_parameter("aruco_dictionary", params_.aruco_dictionary);
  this->declare_parameter("color_topic", params_.color_topic);
  this->declare_parameter("color_camera_info_topic", params_.color_camera_info_topic);
  this->declare_parameter("depth_topic", params_.depth_topic);
  this->declare_parameter("depth_camera_info_topic", params_.depth_camera_info_topic);
  this->declare_parameter(
    "depth_to_color_extrinsics_topic", params_.depth_to_color_extrinsics_topic);
  this->declare_parameter(
    "depth_registered_to_color", params_.depth_registered_to_color);
  this->declare_parameter("handeye_config_path", std::string());
  this->declare_parameter("base_frame", params_.base_frame);
  this->declare_parameter("flange_frame", params_.flange_frame);
  this->declare_parameter("camera_frame", params_.camera_frame);
  this->declare_parameter("depth_camera_frame", params_.depth_camera_frame);
  this->declare_parameter("move_group_name", params_.move_group_name);
  this->declare_parameter("ee_link", params_.ee_link);
  this->declare_parameter("observation_pose", std::vector<double>());
  this->declare_parameter("workspace_min", std::vector<double>{0.10, -0.25, 0.00});
  this->declare_parameter("workspace_max", std::vector<double>{0.60, 0.25, 0.40});
  this->declare_parameter("table_size", std::vector<double>{0.8, 0.8, 0.04});
  this->declare_parameter("home_pose", std::vector<double>());
  this->declare_parameter("table_height", 0.0);
  this->declare_parameter("depth_min", params_.depth_min);
  this->declare_parameter("depth_max", params_.depth_max);
  this->declare_parameter("pregrasp_offset_m", params_.pregrasp_offset_m);
  this->declare_parameter("grasp_surface_offset_m", params_.grasp_surface_offset_m);
  this->declare_parameter("lift_distance_m", params_.lift_distance_m);
  this->declare_parameter(
    "release_after_lift_delay_s", params_.release_after_lift_delay_s);
  this->declare_parameter(
    "require_gripper_open_feedback", params_.require_gripper_open_feedback);
  this->declare_parameter(
    "require_gripper_release_feedback", params_.require_gripper_release_feedback);
  this->declare_parameter("gripper_open_width_m", params_.gripper_open_width_m);
  this->declare_parameter("gripper_close_width_m", params_.gripper_close_width_m);
  this->declare_parameter("gripper_force_n", params_.gripper_force_n);
  this->declare_parameter("max_surface_tilt_deg", params_.max_surface_tilt_deg);
  this->declare_parameter("stable_frame_count", params_.stable_frame_count);
  this->declare_parameter("stable_pos_std_m", params_.stable_pos_std_m);
  this->declare_parameter("stable_angle_std_deg", params_.stable_angle_std_deg);
  this->declare_parameter("depth_inward_mask_scale", params_.inward_mask_scale);
  this->declare_parameter("min_object_height_m", params_.min_object_height_m);
  this->declare_parameter("min_plane_points", params_.min_plane_points);
  this->declare_parameter("control_joint_topic", params_.control_joint_topic);
  this->declare_parameter("feedback_joint_states_topic", params_.feedback_joint_states_topic);
  this->declare_parameter(
    "base_scan_joint_command_topic", params_.base_scan_joint_command_topic);
  this->declare_parameter("gripper_trajectory_topic", params_.gripper_trajectory_topic);
  this->declare_parameter("feedback_tcp_pose_topic", params_.feedback_tcp_pose_topic);
  this->declare_parameter(
    "feedback_gripper_status_topic", params_.feedback_gripper_status_topic);
  this->declare_parameter("enable_base_scan", params_.enable_base_scan);
  this->declare_parameter("base_scan_joint_name", params_.base_scan_joint_name);
  this->declare_parameter("base_scan_min_rad", params_.base_scan_min_rad);
  this->declare_parameter("base_scan_max_rad", params_.base_scan_max_rad);
  this->declare_parameter("base_scan_step_rad", params_.base_scan_step_rad);
  this->declare_parameter(
    "base_scan_initial_direction", params_.base_scan_initial_direction);
  this->declare_parameter(
    "base_scan_command_interval_s", params_.base_scan_command_interval_s);
  this->declare_parameter("base_scan_settle_s", params_.base_scan_settle_s);
  this->declare_parameter("base_scan_wait_timeout_s", params_.base_scan_wait_timeout_s);

  params_.aruco_dictionary = this->get_parameter("aruco_dictionary").as_string();
  params_.color_topic = this->get_parameter("color_topic").as_string();
  params_.color_camera_info_topic = this->get_parameter("color_camera_info_topic").as_string();
  params_.depth_topic = this->get_parameter("depth_topic").as_string();
  params_.depth_camera_info_topic = this->get_parameter("depth_camera_info_topic").as_string();
  params_.depth_to_color_extrinsics_topic =
    this->get_parameter("depth_to_color_extrinsics_topic").as_string();
  params_.depth_registered_to_color =
    this->get_parameter("depth_registered_to_color").as_bool();
  params_.handeye_config_path = this->get_parameter("handeye_config_path").as_string();
  params_.base_frame = this->get_parameter("base_frame").as_string();
  params_.flange_frame = this->get_parameter("flange_frame").as_string();
  params_.camera_frame = this->get_parameter("camera_frame").as_string();
  params_.depth_camera_frame = this->get_parameter("depth_camera_frame").as_string();
  params_.move_group_name = this->get_parameter("move_group_name").as_string();
  params_.ee_link = this->get_parameter("ee_link").as_string();
  params_.observation_pose = this->get_parameter("observation_pose").as_double_array();
  params_.workspace_min = this->get_parameter("workspace_min").as_double_array();
  params_.workspace_max = this->get_parameter("workspace_max").as_double_array();
  params_.table_size = this->get_parameter("table_size").as_double_array();
  params_.home_pose = this->get_parameter("home_pose").as_double_array();
  params_.table_height = this->get_parameter("table_height").as_double();
  params_.depth_min = this->get_parameter("depth_min").as_double();
  params_.depth_max = this->get_parameter("depth_max").as_double();
  params_.pregrasp_offset_m = this->get_parameter("pregrasp_offset_m").as_double();
  params_.grasp_surface_offset_m = this->get_parameter("grasp_surface_offset_m").as_double();
  params_.lift_distance_m = this->get_parameter("lift_distance_m").as_double();
  params_.release_after_lift_delay_s =
    this->get_parameter("release_after_lift_delay_s").as_double();
  params_.require_gripper_open_feedback =
    this->get_parameter("require_gripper_open_feedback").as_bool();
  params_.require_gripper_release_feedback =
    this->get_parameter("require_gripper_release_feedback").as_bool();
  params_.gripper_open_width_m = this->get_parameter("gripper_open_width_m").as_double();
  params_.gripper_close_width_m = this->get_parameter("gripper_close_width_m").as_double();
  params_.gripper_force_n = this->get_parameter("gripper_force_n").as_double();
  params_.max_surface_tilt_deg = this->get_parameter("max_surface_tilt_deg").as_double();
  params_.stable_frame_count = this->get_parameter("stable_frame_count").as_int();
  params_.stable_pos_std_m = this->get_parameter("stable_pos_std_m").as_double();
  params_.stable_angle_std_deg = this->get_parameter("stable_angle_std_deg").as_double();
  params_.inward_mask_scale = this->get_parameter("depth_inward_mask_scale").as_double();
  params_.min_object_height_m = this->get_parameter("min_object_height_m").as_double();
  params_.min_plane_points = this->get_parameter("min_plane_points").as_int();
  params_.control_joint_topic = this->get_parameter("control_joint_topic").as_string();
  params_.feedback_joint_states_topic =
    this->get_parameter("feedback_joint_states_topic").as_string();
  params_.base_scan_joint_command_topic =
    this->get_parameter("base_scan_joint_command_topic").as_string();
  params_.gripper_trajectory_topic =
    this->get_parameter("gripper_trajectory_topic").as_string();
  params_.feedback_tcp_pose_topic =
    this->get_parameter("feedback_tcp_pose_topic").as_string();
  params_.feedback_gripper_status_topic =
    this->get_parameter("feedback_gripper_status_topic").as_string();
  params_.enable_base_scan = this->get_parameter("enable_base_scan").as_bool();
  params_.base_scan_joint_name = this->get_parameter("base_scan_joint_name").as_string();
  params_.base_scan_min_rad = this->get_parameter("base_scan_min_rad").as_double();
  params_.base_scan_max_rad = this->get_parameter("base_scan_max_rad").as_double();
  params_.base_scan_step_rad = this->get_parameter("base_scan_step_rad").as_double();
  params_.base_scan_initial_direction =
    this->get_parameter("base_scan_initial_direction").as_double();
  params_.base_scan_command_interval_s =
    this->get_parameter("base_scan_command_interval_s").as_double();
  params_.base_scan_settle_s = this->get_parameter("base_scan_settle_s").as_double();
  params_.base_scan_wait_timeout_s =
    this->get_parameter("base_scan_wait_timeout_s").as_double();

  if (params_.aruco_dictionary != "DICT_4X4_50") {
    RCLCPP_WARN(
      get_logger(),
      "当前实现仅稳定验证了 DICT_4X4_50，收到参数 %s 仍会尝试初始化。",
      params_.aruco_dictionary.c_str());
  }

  const auto dictionary_id = cv::aruco::DICT_4X4_50;
  dictionary_ = cv::aruco::getPredefinedDictionary(dictionary_id);
  detector_params_ = cv::aruco::DetectorParameters::create();

  RCLCPP_INFO(
    get_logger(),
    "深度模式: %s",
    params_.depth_registered_to_color ? "registered_to_color" : "raw_depth_with_extrinsics");
}

void ArucoGraspExecutor::validate_parameters() const
{
  if (params_.handeye_config_path.empty()) {
    throw std::runtime_error("handeye_config_path 不能为空");
  }
  if (params_.observation_pose.size() != 6) {
    throw std::runtime_error("observation_pose 必须为 [x,y,z,roll,pitch,yaw]");
  }
  if (params_.workspace_min.size() != 3 || params_.workspace_max.size() != 3) {
    throw std::runtime_error("workspace_min/workspace_max 必须各有 3 个元素");
  }
  if (params_.table_size.size() != 3) {
    throw std::runtime_error("table_size 必须有 3 个元素");
  }
  if (params_.home_pose.size() != 6) {
    throw std::runtime_error("home_pose 必须为 [x,y,z,roll,pitch,yaw]");
  }
  if (params_.base_scan_min_rad >= params_.base_scan_max_rad) {
    throw std::runtime_error("base_scan_min_rad 必须小于 base_scan_max_rad");
  }
  if (params_.base_scan_step_rad <= 0.0) {
    throw std::runtime_error("base_scan_step_rad 必须大于 0");
  }
  if (std::abs(params_.base_scan_initial_direction) <= 0.0) {
    throw std::runtime_error("base_scan_initial_direction 不能为 0");
  }
  if (params_.base_scan_command_interval_s <= 0.0) {
    throw std::runtime_error("base_scan_command_interval_s 必须大于 0");
  }
  if (params_.base_scan_settle_s < 0.0) {
    throw std::runtime_error("base_scan_settle_s 不能小于 0");
  }
  if (params_.base_scan_wait_timeout_s <= 0.0) {
    throw std::runtime_error("base_scan_wait_timeout_s 必须大于 0");
  }
}

void ArucoGraspExecutor::setup_ros_interfaces()
{
  sensor_callback_group_ =
    create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  service_callback_group_ =
    create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  debug_timer_callback_group_ =
    create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

  rclcpp::SubscriptionOptions sensor_options;
  sensor_options.callback_group = sensor_callback_group_;
  rclcpp::SubscriptionOptions pose_options;
  pose_options.callback_group = sensor_callback_group_;

  color_sub_ = create_subscription<sensor_msgs::msg::Image>(
    params_.color_topic, rclcpp::SensorDataQoS(),
    std::bind(&ArucoGraspExecutor::color_callback, this, std::placeholders::_1),
    sensor_options);
  depth_sub_ = create_subscription<sensor_msgs::msg::Image>(
    params_.depth_topic, rclcpp::SensorDataQoS(),
    std::bind(&ArucoGraspExecutor::depth_callback, this, std::placeholders::_1),
    sensor_options);
  color_camera_info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
    params_.color_camera_info_topic, rclcpp::SensorDataQoS(),
    std::bind(&ArucoGraspExecutor::color_camera_info_callback, this, std::placeholders::_1),
    sensor_options);
  depth_camera_info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
    params_.depth_camera_info_topic, rclcpp::SensorDataQoS(),
    std::bind(&ArucoGraspExecutor::depth_camera_info_callback, this, std::placeholders::_1),
    sensor_options);
  depth_to_color_extrinsics_sub_ = create_subscription<orbbec_camera_msgs::msg::Extrinsics>(
    params_.depth_to_color_extrinsics_topic, rclcpp::QoS(1).transient_local(),
    std::bind(
      &ArucoGraspExecutor::depth_to_color_extrinsics_callback, this,
      std::placeholders::_1),
    sensor_options);
  feedback_tcp_pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
    params_.feedback_tcp_pose_topic, rclcpp::QoS(10),
    std::bind(
      &ArucoGraspExecutor::feedback_tcp_pose_callback, this,
      std::placeholders::_1),
    pose_options);
  feedback_joint_states_sub_ = create_subscription<sensor_msgs::msg::JointState>(
    params_.feedback_joint_states_topic, rclcpp::QoS(10),
    std::bind(
      &ArucoGraspExecutor::feedback_joint_states_callback, this,
      std::placeholders::_1),
    pose_options);
  feedback_gripper_status_sub_ = create_subscription<agx_arm_msgs::msg::GripperStatus>(
    params_.feedback_gripper_status_topic, rclcpp::QoS(10),
    std::bind(
      &ArucoGraspExecutor::feedback_gripper_status_callback, this,
      std::placeholders::_1),
    pose_options);

  target_pub_ = create_publisher<msg::ArucoGraspTarget>("~/target", 10);
  marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("~/debug_markers", 10);
  fresh_joint_states_pub_ = create_publisher<sensor_msgs::msg::JointState>(
    "~/fresh_joint_states", rclcpp::QoS(10));
  gripper_pub_ = create_publisher<sensor_msgs::msg::JointState>(params_.control_joint_topic, 10);
  base_scan_joint_pub_ =
    create_publisher<sensor_msgs::msg::JointState>(params_.base_scan_joint_command_topic, 10);
  gripper_trajectory_pub_ =
    create_publisher<trajectory_msgs::msg::JointTrajectory>(
    params_.gripper_trajectory_topic, 10);

  grab_srv_ = create_service<srv::GrabNearestAruco>(
    "~/grab_nearest",
    std::bind(
      &ArucoGraspExecutor::grab_nearest, this,
      std::placeholders::_1, std::placeholders::_2),
    rmw_qos_profile_services_default,
    service_callback_group_);
  move_to_observation_srv_ = create_service<std_srvs::srv::Trigger>(
    "~/move_to_observation",
    std::bind(
      &ArucoGraspExecutor::move_to_observation, this,
      std::placeholders::_1, std::placeholders::_2),
    rmw_qos_profile_services_default,
    service_callback_group_);
  debug_detection_timer_ = create_wall_timer(
    std::chrono::milliseconds(200),
    std::bind(&ArucoGraspExecutor::debug_detection_timer_callback, this),
    debug_timer_callback_group_);
}

void ArucoGraspExecutor::initialize_moveit()
{
  move_group_ = std::make_shared<moveit::planning_interface::MoveGroupInterface>(
    shared_from_this(), params_.move_group_name);
  move_group_->setPoseReferenceFrame(params_.base_frame);
  move_group_->setEndEffectorLink(params_.ee_link);
  move_group_->setPlanningTime(5.0);
  move_group_->setNumPlanningAttempts(5);
  move_group_->setMaxVelocityScalingFactor(0.2);
  move_group_->setMaxAccelerationScalingFactor(0.2);
  move_group_->setGoalPositionTolerance(0.003);
  move_group_->setGoalOrientationTolerance(0.05);
  move_group_->allowReplanning(true);
}

void ArucoGraspExecutor::publish_handeye_static_tf()
{
  geometry_msgs::msg::TransformStamped msg;
  msg.header.stamp = now();
  msg.header.frame_id = params_.flange_frame;
  msg.child_frame_id = handeye_.child_frame;
  msg.transform = tf2::eigenToTransform(handeye_.transform).transform;
  static_tf_broadcaster_->sendTransform(msg);

  RCLCPP_INFO(
    get_logger(),
    "已发布静态手眼 TF: %s -> %s",
    msg.header.frame_id.c_str(), msg.child_frame_id.c_str());
}

void ArucoGraspExecutor::color_callback(const sensor_msgs::msg::Image::ConstSharedPtr msg)
{
  std::lock_guard<std::mutex> lock(data_mutex_);
  latest_color_ = msg;
}

void ArucoGraspExecutor::depth_callback(const sensor_msgs::msg::Image::ConstSharedPtr msg)
{
  std::lock_guard<std::mutex> lock(data_mutex_);
  latest_depth_ = msg;
}

void ArucoGraspExecutor::color_camera_info_callback(
  const sensor_msgs::msg::CameraInfo::ConstSharedPtr msg)
{
  std::lock_guard<std::mutex> lock(data_mutex_);
  latest_color_camera_info_ = msg;
  color_camera_model_.fromCameraInfo(msg);
  color_camera_model_ready_ = true;
}

void ArucoGraspExecutor::depth_camera_info_callback(
  const sensor_msgs::msg::CameraInfo::ConstSharedPtr msg)
{
  std::lock_guard<std::mutex> lock(data_mutex_);
  latest_depth_camera_info_ = msg;
  depth_camera_model_.fromCameraInfo(msg);
  depth_camera_model_ready_ = true;
}

void ArucoGraspExecutor::depth_to_color_extrinsics_callback(
  const orbbec_camera_msgs::msg::Extrinsics::ConstSharedPtr msg)
{
  std::lock_guard<std::mutex> lock(data_mutex_);
  latest_depth_to_color_extrinsics_ = msg;
  depth_to_color_extrinsics_ready_ = true;
}

void ArucoGraspExecutor::feedback_tcp_pose_callback(
  const geometry_msgs::msg::PoseStamped::ConstSharedPtr msg)
{
  std::lock_guard<std::mutex> lock(data_mutex_);
  latest_feedback_tcp_pose_ = msg;
}

void ArucoGraspExecutor::feedback_joint_states_callback(
  const sensor_msgs::msg::JointState::ConstSharedPtr msg)
{
  auto fresh_msg = *msg;
  fresh_msg.header.stamp = now();
  fresh_joint_states_pub_->publish(fresh_msg);

  std::lock_guard<std::mutex> lock(data_mutex_);
  latest_feedback_joint_states_ = msg;
}

void ArucoGraspExecutor::feedback_gripper_status_callback(
  const agx_arm_msgs::msg::GripperStatus::ConstSharedPtr msg)
{
  std::lock_guard<std::mutex> lock(data_mutex_);
  latest_gripper_status_ = msg;
}

void ArucoGraspExecutor::debug_detection_timer_callback()
{
  (void)detect_candidates_locked();
}

void ArucoGraspExecutor::move_to_observation(
  const std::shared_ptr<std_srvs::srv::Trigger::Request> /*request*/,
  std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
  std::string failure_reason;
  const bool success = move_to_observation_pose(&failure_reason);
  response->success = success;
  response->message = success ? "moved to observation pose" : failure_reason;
}

void ArucoGraspExecutor::grab_nearest(
  const std::shared_ptr<srv::GrabNearestAruco::Request> /*request*/,
  std::shared_ptr<srv::GrabNearestAruco::Response> response)
{
  response->success = false;
  response->marker_id = -1;
  response->message = "unknown failure";

  std::string failure_reason;
  if (!move_to_observation_pose(&failure_reason)) {
    response->message = "failed to move to observation pose: " + failure_reason;
    return;
  }

  base_scan_target_initialized_ = false;
  last_base_scan_command_time_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
  last_base_scan_motion_done_time_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());
  auto candidate = wait_for_stable_candidate(&failure_reason);
  if (!candidate) {
    response->message = failure_reason;
    return;
  }

  if (!control_gripper(params_.gripper_open_width_m, params_.gripper_force_n, &failure_reason)) {
    RCLCPP_WARN(
      get_logger(),
      "抓取前张开夹爪反馈未达标: %s",
      failure_reason.c_str());
    if (params_.require_gripper_open_feedback) {
      response->message = "failed to open gripper: " + failure_reason;
      return;
    }
  }
  rclcpp::sleep_for(std::chrono::milliseconds(500));

  if (!execute_grasp_sequence(*candidate, &failure_reason)) {
    response->message = failure_reason;
    response->marker_id = candidate->marker_id;
    response->pregrasp_pose.header.frame_id = params_.base_frame;
    response->pregrasp_pose.pose = to_pose_msg(candidate->pose_result.pregrasp_pose);
    response->grasp_pose.header.frame_id = params_.base_frame;
    response->grasp_pose.pose = to_pose_msg(candidate->pose_result.grasp_pose);
    return;
  }

  response->success = true;
  response->message = "grasp completed";
  response->marker_id = candidate->marker_id;
  response->pregrasp_pose.header.frame_id = params_.base_frame;
  response->pregrasp_pose.header.stamp = now();
  response->pregrasp_pose.pose = to_pose_msg(candidate->pose_result.pregrasp_pose);
  response->grasp_pose.header.frame_id = params_.base_frame;
  response->grasp_pose.header.stamp = now();
  response->grasp_pose.pose = to_pose_msg(candidate->pose_result.grasp_pose);
}

std::vector<DetectedCandidate> ArucoGraspExecutor::detect_candidates_locked()
{
  std::vector<DetectedCandidate> candidates;
  sensor_msgs::msg::Image::ConstSharedPtr color_msg;
  sensor_msgs::msg::Image::ConstSharedPtr depth_msg;
  sensor_msgs::msg::CameraInfo::ConstSharedPtr color_camera_info_msg;
  sensor_msgs::msg::CameraInfo::ConstSharedPtr depth_camera_info_msg;
  orbbec_camera_msgs::msg::Extrinsics::ConstSharedPtr depth_to_color_extrinsics_msg;
  image_geometry::PinholeCameraModel color_camera_model;
  image_geometry::PinholeCameraModel depth_camera_model;
  bool color_camera_model_ready = false;
  bool depth_camera_model_ready = false;
  bool depth_to_color_extrinsics_ready = false;

  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    color_msg = latest_color_;
    depth_msg = latest_depth_;
    color_camera_info_msg = latest_color_camera_info_;
    depth_camera_info_msg = latest_depth_camera_info_;
    depth_to_color_extrinsics_msg = latest_depth_to_color_extrinsics_;
    color_camera_model = color_camera_model_;
    depth_camera_model = depth_camera_model_;
    color_camera_model_ready = color_camera_model_ready_;
    depth_camera_model_ready = depth_camera_model_ready_;
    depth_to_color_extrinsics_ready = depth_to_color_extrinsics_ready_;
  }

  if (
    !color_msg || !depth_msg || !color_camera_info_msg ||
    !depth_camera_info_msg ||
    (!params_.depth_registered_to_color && !depth_to_color_extrinsics_msg) ||
    !color_camera_model_ready || !depth_camera_model_ready ||
    (!params_.depth_registered_to_color && !depth_to_color_extrinsics_ready))
  {
    std::stringstream missing_stream;
    missing_stream << "waiting for perception data:";
    if (!color_msg) {
      missing_stream << " color";
    }
    if (!depth_msg) {
      missing_stream << " depth";
    }
    if (!color_camera_info_msg) {
      missing_stream << " color_camera_info";
    }
    if (!depth_camera_info_msg) {
      missing_stream << " depth_camera_info";
    }
    if (!params_.depth_registered_to_color && !depth_to_color_extrinsics_msg) {
      missing_stream << " depth_to_color_extrinsics";
    }
    const auto status = missing_stream.str();
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000, "%s", status.c_str());
    set_last_detection_status(status);
    return candidates;
  }

  cv_bridge::CvImageConstPtr color_cv;
  cv_bridge::CvImageConstPtr depth_cv;
  try {
    color_cv = cv_bridge::toCvShare(color_msg, sensor_msgs::image_encodings::BGR8);
    depth_cv = cv_bridge::toCvShare(depth_msg);
  } catch (const cv_bridge::Exception & ex) {
    RCLCPP_WARN(get_logger(), "cv_bridge 转换失败: %s", ex.what());
    set_last_detection_status(std::string("cv_bridge conversion failed: ") + ex.what());
    return candidates;
  }

  const Eigen::Isometry3d depth_to_color_transform =
    depth_to_color_extrinsics_msg ?
    extrinsics_msg_to_transform(*depth_to_color_extrinsics_msg) :
    Eigen::Isometry3d::Identity();
  const bool depth_registered_to_color = params_.depth_registered_to_color;

  std::vector<int> ids;
  std::vector<std::vector<cv::Point2f>> corners;
  cv::aruco::detectMarkers(color_cv->image, dictionary_, corners, ids, detector_params_);
  if (ids.empty()) {
    marker_pub_->publish(build_debug_markers({}, std::nullopt));
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000, "当前画面未检测到 ArUco");
    set_last_detection_status("no aruco marker detected in current color frame");
    return candidates;
  }

  std::stringstream rejected_stream;
  for (size_t i = 0; i < ids.size(); ++i) {
    auto candidate = build_candidate(
      ids[i], corners[i], color_cv->image, depth_cv->image, color_camera_model,
      depth_camera_model, depth_registered_to_color, depth_to_color_transform,
      color_msg->header.stamp);
    if (candidate) {
      candidates.push_back(*candidate);
      if (!candidate->valid) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "marker %d 被过滤: %s",
          candidate->marker_id, candidate->reject_reason.c_str());
        rejected_stream << "marker " << candidate->marker_id << ": " <<
          candidate->reject_reason << "; ";
      }
    }
  }

  std::string failure_reason;
  const auto selected = select_best_candidate(candidates, &failure_reason);
  if (selected) {
    target_pub_->publish(build_target_msg(*selected));
    set_last_detection_status("selected marker " + std::to_string(selected->marker_id));
  } else if (!failure_reason.empty()) {
    set_last_detection_status(failure_reason);
  } else if (!rejected_stream.str().empty()) {
    set_last_detection_status(rejected_stream.str());
  } else {
    set_last_detection_status("no valid candidates");
  }
  marker_pub_->publish(build_debug_markers(candidates, selected));

  return candidates;
}

std::optional<DetectedCandidate> ArucoGraspExecutor::select_best_candidate(
  const std::vector<DetectedCandidate> & candidates,
  std::string * failure_reason)
{
  double best_distance = std::numeric_limits<double>::max();
  std::optional<DetectedCandidate> best_candidate;
  std::stringstream failure_stream;
  std::string pose_source;
  const auto current_pose_opt = get_current_tcp_pose(&pose_source);
  if (!current_pose_opt) {
    failure_stream << "current tcp pose unavailable; ";
  }

  for (const auto & candidate : candidates) {
    if (!candidate.valid) {
      failure_stream << "marker " << candidate.marker_id << ": " << candidate.reject_reason << "; ";
      continue;
    }
    double distance = static_cast<double>(candidate.marker_id);
    if (current_pose_opt) {
      distance = point_segment_distance(
        candidate.pose_result.pregrasp_pose.translation(), current_pose_opt->translation());
    }
    if (distance < best_distance) {
      best_distance = distance;
      best_candidate = candidate;
    }
  }

  if (best_candidate && current_pose_opt) {
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "目标排序使用当前 TCP 位姿，来源: %s", pose_source.c_str());
  }

  if (!best_candidate && failure_reason) {
    *failure_reason = failure_stream.str().empty() ? "no valid candidates" : failure_stream.str();
  }
  return best_candidate;
}

std::optional<DetectedCandidate> ArucoGraspExecutor::wait_for_stable_candidate(
  std::string * failure_reason)
{
  const auto wait_timeout_s =
    params_.enable_base_scan ? params_.base_scan_wait_timeout_s : 5.0;
  const auto deadline = now() + rclcpp::Duration::from_seconds(wait_timeout_s);
  std::string latest_failure = "no candidate observed";

  while (rclcpp::ok() && now() < deadline) {
    auto candidates = detect_candidates_locked();
    std::string selection_failure;
    std::optional<DetectedCandidate> best_candidate =
      select_best_candidate(candidates, &selection_failure);
    if (!best_candidate) {
      latest_failure = selection_failure.empty() ? get_last_detection_status() : selection_failure;
      RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "等待稳定候选中: %s", latest_failure.c_str());
      if (params_.enable_base_scan) {
        std::string scan_failure;
        if (!publish_base_scan_command(&scan_failure)) {
          latest_failure = latest_failure + "; base scan: " + scan_failure;
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "环视扫描命令未发送: %s", scan_failure.c_str());
        }
      }
    }

    if (best_candidate) {
      if (params_.enable_base_scan) {
        hold_current_arm_joints();
      }
      auto & history = candidate_history_[best_candidate->marker_id];
      history.push_back({best_candidate->center_base, best_candidate->normal_base});
      while (static_cast<int>(history.size()) > params_.stable_frame_count) {
        history.pop_front();
      }
      if (static_cast<int>(history.size()) == params_.stable_frame_count) {
        const auto stability = evaluate_stability(history);
        if (
          stability.position_stddev <= params_.stable_pos_std_m &&
          stability.angle_stddev_deg <= params_.stable_angle_std_deg)
        {
          return best_candidate;
        }
        latest_failure = "candidate observed but not stable enough";
      } else {
        latest_failure = "candidate history not full yet";
      }
    }

    rclcpp::sleep_for(std::chrono::milliseconds(100));
  }

  if (failure_reason) {
    *failure_reason = latest_failure;
  }
  return std::nullopt;
}

std::optional<DetectedCandidate> ArucoGraspExecutor::build_candidate(
  int marker_id,
  const std::vector<cv::Point2f> & corners,
  const cv::Mat & /*color_image*/,
  const cv::Mat & depth_image,
  const image_geometry::PinholeCameraModel & color_camera_model,
  const image_geometry::PinholeCameraModel & depth_camera_model,
  bool depth_registered_to_color,
  const Eigen::Isometry3d & depth_to_color_transform,
  const rclcpp::Time & stamp) const
{
  DetectedCandidate candidate;
  candidate.marker_id = marker_id;
  candidate.dictionary = params_.aruco_dictionary;
  candidate.stamp = stamp;
  candidate.valid = false;

  auto points = collect_depth_points(
    corners, cv::Size(color_camera_model.fullResolution().width, color_camera_model.fullResolution().height),
    depth_image, color_camera_model, depth_camera_model, depth_registered_to_color,
    depth_to_color_transform);
  if (static_cast<int>(points.size()) < params_.min_plane_points) {
    points = fallback_marker_points(
      corners, depth_image, color_camera_model, depth_camera_model, depth_registered_to_color,
      depth_to_color_transform);
  }
  if (points.size() < 3) {
    candidate.reject_reason = "insufficient depth points";
    return candidate;
  }

  const auto plane = fit_plane_svd(points, Eigen::Vector3d::Zero());
  if (!plane.success) {
    candidate.reject_reason = "plane fitting failed";
    return candidate;
  }

  const cv::Point2f edge_midpoint = 0.5f * (corners[0] + corners[1]);
  const cv::Point2f opposite_midpoint = 0.5f * (corners[2] + corners[3]);
  const auto edge_mid_3d = depth_pixel_to_point(
    edge_midpoint, depth_image, color_camera_model, depth_camera_model, depth_registered_to_color,
    depth_to_color_transform);
  const auto opposite_mid_3d = depth_pixel_to_point(
    opposite_midpoint, depth_image, color_camera_model, depth_camera_model,
    depth_registered_to_color,
    depth_to_color_transform);
  if (!edge_mid_3d || !opposite_mid_3d) {
    candidate.reject_reason = "missing edge depth";
    return candidate;
  }

  candidate.center_camera = plane.centroid;
  candidate.normal_camera = plane.normal;
  candidate.edge_direction_camera = (*edge_mid_3d - *opposite_mid_3d).normalized();
  candidate.plane_rmse = plane.rmse;

  Eigen::Isometry3d camera_to_base;
  try {
    camera_to_base = lookup_transform(params_.base_frame, params_.camera_frame, stamp);
  } catch (const tf2::TransformException & ex) {
    candidate.reject_reason = std::string("tf lookup failed: ") + ex.what();
    return candidate;
  }

  candidate.center_base = camera_to_base * candidate.center_camera;
  candidate.normal_base = camera_to_base.linear() * candidate.normal_camera;
  candidate.edge_direction_base = camera_to_base.linear() * candidate.edge_direction_camera;
  candidate.object_height_m = candidate.center_base.z() - params_.table_height;

  const Eigen::Vector3d workspace_min = vector_from_param(params_.workspace_min, "workspace_min");
  const Eigen::Vector3d workspace_max = vector_from_param(params_.workspace_max, "workspace_max");
  if (!within_workspace(candidate.center_base, workspace_min, workspace_max)) {
    std::ostringstream stream;
    stream << "outside workspace center=("
           << candidate.center_base.x() << ", "
           << candidate.center_base.y() << ", "
           << candidate.center_base.z() << ") min=("
           << workspace_min.x() << ", "
           << workspace_min.y() << ", "
           << workspace_min.z() << ") max=("
           << workspace_max.x() << ", "
           << workspace_max.y() << ", "
           << workspace_max.z() << ")";
    candidate.reject_reason = stream.str();
    return candidate;
  }

  if (candidate.object_height_m <= params_.min_object_height_m) {
    candidate.reject_reason = "object height too low";
    return candidate;
  }

  const Eigen::Vector3d table_up = Eigen::Vector3d::UnitZ();
  const double tilt_deg =
    std::acos(
    std::clamp(
      candidate.normal_base.normalized().dot(table_up), -1.0,
      1.0)) * 180.0 / M_PI;
  if (tilt_deg > params_.max_surface_tilt_deg) {
    candidate.reject_reason = "surface tilt exceeds limit";
    return candidate;
  }

  candidate.pose_result = build_vertical_grasp_poses(
    candidate.center_base,
    candidate.normal_base,
    candidate.edge_direction_base,
    table_up,
    params_.pregrasp_offset_m,
    params_.grasp_surface_offset_m,
    params_.lift_distance_m);
  if (!candidate.pose_result.success) {
    candidate.reject_reason = candidate.pose_result.error;
    return candidate;
  }

  candidate.valid = true;
  return candidate;
}

std::vector<Eigen::Vector3d> ArucoGraspExecutor::collect_depth_points(
  const std::vector<cv::Point2f> & corners,
  const cv::Size & color_image_size,
  const cv::Mat & depth_image,
  const image_geometry::PinholeCameraModel & color_camera_model,
  const image_geometry::PinholeCameraModel & depth_camera_model,
  bool depth_registered_to_color,
  const Eigen::Isometry3d & depth_to_color_transform) const
{
  std::vector<Eigen::Vector3d> points;
  if (corners.size() != 4) {
    return points;
  }

  std::vector<cv::Point> shrunk_polygon;
  cv::Point2f center(0.0F, 0.0F);
  for (const auto & corner : corners) {
    center += corner;
  }
  center *= 0.25F;
  shrunk_polygon.reserve(4);
  for (const auto & corner : corners) {
    const cv::Point2f shrunk = center +
      static_cast<float>(params_.inward_mask_scale) * (corner - center);
    shrunk_polygon.emplace_back(cvRound(shrunk.x), cvRound(shrunk.y));
  }

  cv::Mat mask = cv::Mat::zeros(color_image_size.height, color_image_size.width, CV_8UC1);
  cv::fillConvexPoly(mask, shrunk_polygon, cv::Scalar(255));

  for (int v = 0; v < depth_image.rows; ++v) {
    for (int u = 0; u < depth_image.cols; ++u) {
      const double depth_m = read_depth_meters(depth_image, u, v);
      if (depth_m < params_.depth_min || depth_m > params_.depth_max) {
        continue;
      }
      Eigen::Vector3d point_color;
      if (depth_registered_to_color) {
        const cv::Point3d color_ray = color_camera_model.projectPixelTo3dRay(cv::Point2d(u, v));
        point_color = Eigen::Vector3d(
          color_ray.x * depth_m,
          color_ray.y * depth_m,
          color_ray.z * depth_m);
      } else {
        const cv::Point3d depth_ray = depth_camera_model.projectPixelTo3dRay(cv::Point2d(u, v));
        const Eigen::Vector3d point_depth(
          depth_ray.x * depth_m,
          depth_ray.y * depth_m,
          depth_ray.z * depth_m);
        point_color = depth_to_color_transform * point_depth;
      }
      if (point_color.z() <= 1e-6) {
        continue;
      }
      const cv::Point3d point_color_cv(point_color.x(), point_color.y(), point_color.z());
      const cv::Point2d color_uv = color_camera_model.project3dToPixel(point_color_cv);
      const int cu = cvRound(color_uv.x);
      const int cv = cvRound(color_uv.y);
      if (cu < 0 || cv < 0 || cu >= mask.cols || cv >= mask.rows) {
        continue;
      }
      if (mask.at<std::uint8_t>(cv, cu) == 0) {
        continue;
      }
      points.push_back(point_color);
    }
  }
  return points;
}

std::vector<Eigen::Vector3d> ArucoGraspExecutor::fallback_marker_points(
  const std::vector<cv::Point2f> & corners,
  const cv::Mat & depth_image,
  const image_geometry::PinholeCameraModel & color_camera_model,
  const image_geometry::PinholeCameraModel & depth_camera_model,
  bool depth_registered_to_color,
  const Eigen::Isometry3d & depth_to_color_transform) const
{
  std::vector<Eigen::Vector3d> points;
  for (const auto & corner : corners) {
    const auto point = depth_pixel_to_point(
      corner, depth_image, color_camera_model, depth_camera_model, depth_registered_to_color,
      depth_to_color_transform);
    if (point) {
      points.push_back(*point);
    }
  }

  cv::Point2f center(0.0F, 0.0F);
  for (const auto & corner : corners) {
    center += corner;
  }
  center *= 0.25F;
  const auto center_point = depth_pixel_to_point(
    center, depth_image, color_camera_model, depth_camera_model, depth_registered_to_color,
    depth_to_color_transform);
  if (center_point) {
    points.push_back(*center_point);
  }
  return points;
}

std::optional<Eigen::Vector3d> ArucoGraspExecutor::depth_pixel_to_point(
  const cv::Point2f & pixel,
  const cv::Mat & depth_image,
  const image_geometry::PinholeCameraModel & color_camera_model,
  const image_geometry::PinholeCameraModel & depth_camera_model,
  bool depth_registered_to_color,
  const Eigen::Isometry3d & depth_to_color_transform) const
{
  constexpr int kRegisteredSearchRadiusPx = 4;
  constexpr double kColorProjectionSearchRadiusPx = 8.0;

  if (depth_registered_to_color) {
    const int center_u = cvRound(pixel.x);
    const int center_v = cvRound(pixel.y);
    std::optional<Eigen::Vector3d> best_point;
    double best_error = std::numeric_limits<double>::max();
    for (int dv = -kRegisteredSearchRadiusPx; dv <= kRegisteredSearchRadiusPx; ++dv) {
      for (int du = -kRegisteredSearchRadiusPx; du <= kRegisteredSearchRadiusPx; ++du) {
        const int u = center_u + du;
        const int v = center_v + dv;
        const double depth_m = read_depth_meters(depth_image, u, v);
        if (depth_m < params_.depth_min || depth_m > params_.depth_max) {
          continue;
        }
        const double error = std::hypot(static_cast<double>(du), static_cast<double>(dv));
        if (error >= best_error) {
          continue;
        }
        const cv::Point3d color_ray = color_camera_model.projectPixelTo3dRay(cv::Point2d(u, v));
        best_point = Eigen::Vector3d(
          color_ray.x * depth_m,
          color_ray.y * depth_m,
          color_ray.z * depth_m);
        best_error = error;
      }
    }
    return best_point;
  }

  std::optional<Eigen::Vector3d> best_point;
  double best_error = std::numeric_limits<double>::max();

  for (int v = 0; v < depth_image.rows; ++v) {
    for (int u = 0; u < depth_image.cols; ++u) {
      const double depth_m = read_depth_meters(depth_image, u, v);
      if (depth_m < params_.depth_min || depth_m > params_.depth_max) {
        continue;
      }
      const cv::Point3d depth_ray = depth_camera_model.projectPixelTo3dRay(cv::Point2d(u, v));
      const Eigen::Vector3d point_depth(
        depth_ray.x * depth_m,
        depth_ray.y * depth_m,
        depth_ray.z * depth_m);
      const Eigen::Vector3d point_color = depth_to_color_transform * point_depth;
      if (point_color.z() <= 1e-6) {
        continue;
      }
      const cv::Point3d point_color_cv(point_color.x(), point_color.y(), point_color.z());
      const cv::Point2d color_uv = color_camera_model.project3dToPixel(point_color_cv);
      const double error =
        std::hypot(color_uv.x - static_cast<double>(pixel.x), color_uv.y - static_cast<double>(pixel.y));
      if (error < kColorProjectionSearchRadiusPx && error < best_error) {
        best_error = error;
        best_point = point_color;
      }
    }
  }
  return best_point;
}

bool ArucoGraspExecutor::execute_grasp_sequence(
  const DetectedCandidate & candidate,
  std::string * failure_reason)
{
  update_table_collision_object();

  PoseComputationResult active_pose_result = candidate.pose_result;
  std::string pregrasp_failure;
  if (!plan_and_execute_pose(active_pose_result.pregrasp_pose, &pregrasp_failure)) {
    const auto current_tcp_pose = get_current_tcp_pose();
    if (current_tcp_pose) {
      const auto fallback_pose_result = build_current_orientation_fallback_poses(
        candidate,
        *current_tcp_pose,
        params_.pregrasp_offset_m,
        params_.grasp_surface_offset_m,
        params_.lift_distance_m);
      if (fallback_pose_result) {
        std::string fallback_failure;
        if (plan_and_execute_pose(fallback_pose_result->pregrasp_pose, &fallback_failure)) {
          RCLCPP_WARN(
            get_logger(),
            "严格垂直预抓取不可达，已退化为保持当前 TCP 朝向接近目标。");
          active_pose_result = *fallback_pose_result;
        } else {
          if (failure_reason) {
            *failure_reason =
              "vertical pregrasp failed: " + pregrasp_failure +
              " | current-orientation fallback failed: " + fallback_failure;
          }
          return false;
        }
      } else {
        if (failure_reason) {
          *failure_reason =
            "vertical pregrasp failed: " + pregrasp_failure +
            " | current-orientation fallback rejected";
        }
        return false;
      }
    } else {
      if (failure_reason) {
        *failure_reason =
          "vertical pregrasp failed: " + pregrasp_failure +
          " | current tcp pose unavailable";
      }
      return false;
    }
  }

  if (!execute_cartesian_segment(active_pose_result.grasp_pose, failure_reason)) {
    return false;
  }
  if (!control_gripper(params_.gripper_close_width_m, params_.gripper_force_n, failure_reason)) {
    return false;
  }
  rclcpp::sleep_for(std::chrono::milliseconds(400));

  const auto release_after_lift_failure =
    [this](const std::string & lift_failure, std::string * failure_reason) {
      std::string release_failure;
      if (!control_gripper(params_.gripper_open_width_m, params_.gripper_force_n, &release_failure)) {
        RCLCPP_WARN(
          get_logger(),
          "抬起失败后尝试张开夹爪，但反馈未达标: %s",
          release_failure.c_str());
      }
      if (failure_reason) {
        *failure_reason = lift_failure + " | gripper release attempted after lift failure";
      }
      return false;
    };

  std::string lift_failure;
  if (!execute_cartesian_segment(active_pose_result.lift_pose, &lift_failure)) {
    RCLCPP_WARN(
      get_logger(),
      "夹爪已闭合，但 Cartesian 抬起失败，尝试普通 MoveIt 规划抬起: %s",
      lift_failure.c_str());
    std::string planned_lift_failure;
    if (!plan_and_execute_pose(active_pose_result.lift_pose, &planned_lift_failure)) {
      const std::string target_lift_failure =
        "lift failed after gripper closed: cartesian=" + lift_failure +
        " | planned=" + planned_lift_failure;
      const auto current_tcp_pose = get_current_tcp_pose();
      if (!current_tcp_pose) {
        return release_after_lift_failure(
          target_lift_failure + " | current tcp pose unavailable",
          failure_reason);
      }

      Eigen::Isometry3d current_orientation_lift_pose = *current_tcp_pose;
      current_orientation_lift_pose.translation().z() += params_.lift_distance_m;

      std::string current_cartesian_lift_failure;
      if (execute_cartesian_segment(current_orientation_lift_pose, &current_cartesian_lift_failure)) {
        RCLCPP_WARN(
          get_logger(),
          "目标姿态抬起失败后，已保持当前 TCP 姿态完成垂直抬起。");
      } else {
        RCLCPP_WARN(
          get_logger(),
          "保持当前 TCP 姿态 Cartesian 抬起失败，尝试普通 MoveIt 规划: %s",
          current_cartesian_lift_failure.c_str());
        std::string current_planned_lift_failure;
        if (!plan_and_execute_pose(current_orientation_lift_pose, &current_planned_lift_failure)) {
          const std::string combined_failure =
            "lift failed after gripper closed: cartesian=" + lift_failure +
            " | planned=" + planned_lift_failure +
            " | current_orientation_cartesian=" + current_cartesian_lift_failure +
            " | current_orientation_planned=" + current_planned_lift_failure;
          return release_after_lift_failure(combined_failure, failure_reason);
        }
        RCLCPP_WARN(
          get_logger(),
          "目标姿态抬起失败后，已保持当前 TCP 姿态通过普通 MoveIt 规划完成抬起。");
      }
    } else {
      RCLCPP_WARN(
        get_logger(),
        "Cartesian 抬起失败后，已通过普通 MoveIt 规划完成抬起。");
    }
  }
  const auto release_delay = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::duration<double>(std::max(0.0, params_.release_after_lift_delay_s)));
  rclcpp::sleep_for(release_delay);
  std::string release_failure;
  if (!control_gripper(params_.gripper_open_width_m, params_.gripper_force_n, &release_failure)) {
    RCLCPP_WARN(
      get_logger(),
      "抬起后张开夹爪反馈未达标: %s",
      release_failure.c_str());
    if (params_.require_gripper_release_feedback) {
      if (failure_reason) {
        *failure_reason = "failed to release gripper after lift: " + release_failure;
      }
      return false;
    }
  }
  if (!return_home(failure_reason)) {
    return false;
  }
  return true;
}

bool ArucoGraspExecutor::plan_and_execute_pose(
  const Eigen::Isometry3d & target_pose,
  std::string * failure_reason)
{
  const auto validate_joint_target_pose =
    [this, &target_pose](std::string * error) -> bool {
      std::vector<double> joint_values;
      move_group_->getJointValueTarget(joint_values);
      const auto robot_model = move_group_->getRobotModel();
      const auto * joint_model_group = robot_model->getJointModelGroup(params_.move_group_name);
      if (joint_model_group == nullptr) {
        if (error) {
          *error = "joint model group unavailable";
        }
        return false;
      }
      if (joint_values.empty()) {
        if (error) {
          *error = "joint target is empty";
        }
        return false;
      }

      moveit::core::RobotState state(robot_model);
      state.setToDefaultValues();
      state.setJointGroupPositions(joint_model_group, joint_values);
      state.update();

      const Eigen::Isometry3d achieved_pose = state.getGlobalLinkTransform(params_.ee_link);
      const double position_error = (achieved_pose.translation() - target_pose.translation()).norm();
      const double angle_error = orientation_error_rad(target_pose.linear(), achieved_pose.linear());
      if (position_error > 0.015 || angle_error > 0.25) {
        if (error) {
          std::ostringstream stream;
          stream << "approximate ik target deviates too much"
                 << " pos_err=" << position_error
                 << " angle_err_deg=" << (angle_error * 180.0 / M_PI);
          *error = stream.str();
        }
        return false;
      }
      return true;
    };

  const auto try_plan_and_execute = [this](std::string * error) -> bool {
      moveit::planning_interface::MoveGroupInterface::Plan plan;
      const auto plan_result = move_group_->plan(plan);
      if (plan_result != moveit::core::MoveItErrorCode::SUCCESS) {
        if (error) {
          *error = "plan failed";
        }
        return false;
      }

      const auto execute_result = move_group_->execute(plan);
      if (execute_result != moveit::core::MoveItErrorCode::SUCCESS) {
        if (error) {
          *error = "execution failed";
        }
        return false;
      }
      return true;
    };

  const std::vector<std::pair<std::string, Eigen::Isometry3d>> pose_variants = {
    {"nominal", target_pose},
    {"z_flip_180", rotate_pose_about_local_z(target_pose, M_PI)},
  };

  std::stringstream attempts;
  for (const auto & variant : pose_variants) {
    std::string attempt_error;

    move_group_->clearPoseTargets();
    move_group_->clearPathConstraints();
    move_group_->setStartStateToCurrentState();
    if (move_group_->setJointValueTarget(variant.second, params_.ee_link)) {
      if (try_plan_and_execute(&attempt_error)) {
        return true;
      }
      attempts << variant.first << " exact_ik " << attempt_error << "; ";
    } else {
      attempts << variant.first << " exact_ik unavailable; ";
    }

    move_group_->clearPoseTargets();
    move_group_->clearPathConstraints();
    move_group_->setStartStateToCurrentState();
    if (move_group_->setApproximateJointValueTarget(variant.second, params_.ee_link)) {
      if (!validate_joint_target_pose(&attempt_error)) {
        attempts << variant.first << " approximate_ik " << attempt_error << "; ";
      } else if (try_plan_and_execute(&attempt_error)) {
        RCLCPP_WARN(
          get_logger(),
          "目标位姿采用近似 IK 规划成功，姿态变体: %s",
          variant.first.c_str());
        return true;
      } else {
        attempts << variant.first << " approximate_ik " << attempt_error << "; ";
      }
    } else {
      attempts << variant.first << " approximate_ik unavailable; ";
    }

    move_group_->clearPoseTargets();
    move_group_->clearPathConstraints();
    move_group_->setStartStateToCurrentState();
    move_group_->setPoseTarget(to_pose_msg(variant.second), params_.ee_link);
    if (try_plan_and_execute(&attempt_error)) {
      if (variant.first != "nominal") {
        RCLCPP_WARN(
          get_logger(),
          "目标位姿采用翻腕姿态规划成功，姿态变体: %s",
          variant.first.c_str());
      }
      move_group_->clearPoseTargets();
      return true;
    }
    attempts << variant.first << " pose_target " << attempt_error << "; ";
    move_group_->clearPoseTargets();
  }

  if (failure_reason) {
    *failure_reason = attempts.str().empty() ? "moveit planning failed" : attempts.str();
  }
  RCLCPP_WARN(
    get_logger(),
    "目标位姿规划失败: xyz=(%.3f, %.3f, %.3f)",
    target_pose.translation().x(),
    target_pose.translation().y(),
    target_pose.translation().z());
  return false;
}

bool ArucoGraspExecutor::move_to_observation_pose(std::string * failure_reason)
{
  const Eigen::Isometry3d configured_pose = observation_pose();
  if (plan_and_execute_pose(configured_pose, failure_reason)) {
    return true;
  }

  const auto current_pose_opt = get_current_tcp_pose();
  if (!current_pose_opt) {
    if (failure_reason) {
      *failure_reason = "configured observation pose failed and current tcp pose unavailable";
    }
    return false;
  }
  Eigen::Isometry3d fallback_pose = Eigen::Isometry3d::Identity();
  fallback_pose.translation() = configured_pose.translation();
  fallback_pose.linear() = current_pose_opt->linear();

  std::string fallback_reason;
  if (plan_and_execute_pose(fallback_pose, &fallback_reason)) {
    RCLCPP_WARN(
      get_logger(),
      "观察位完整姿态不可达，已退化为仅移动位置并保持当前姿态。");
    if (failure_reason) {
      *failure_reason = "observation pose fallback succeeded";
    }
    return true;
  }

  if (failure_reason) {
    *failure_reason =
      "configured observation pose failed, fallback with current orientation also failed: " +
      fallback_reason;
  }
  return false;
}

bool ArucoGraspExecutor::execute_cartesian_segment(
  const Eigen::Isometry3d & target_pose,
  std::string * failure_reason)
{
  std::vector<geometry_msgs::msg::Pose> waypoints;
  waypoints.push_back(to_pose_msg(target_pose));

  moveit_msgs::msg::RobotTrajectory trajectory;
  const double fraction = move_group_->computeCartesianPath(
    waypoints, 0.005, 0.0, trajectory, true);
  if (fraction < 0.99) {
    if (failure_reason) {
      std::ostringstream stream;
      stream << "cartesian path fraction too low: " << fraction;
      *failure_reason = stream.str();
    }
    return false;
  }

  moveit::planning_interface::MoveGroupInterface::Plan plan;
  plan.trajectory_ = trajectory;
  const auto execute_result = move_group_->execute(plan);
  if (execute_result != moveit::core::MoveItErrorCode::SUCCESS) {
    if (failure_reason) {
      *failure_reason = "cartesian execution failed";
    }
    return false;
  }
  return true;
}

bool ArucoGraspExecutor::control_gripper(
  double width_m, double force_n,
  std::string * failure_reason)
{
  const double clamped_width = std::clamp(width_m, 0.0, 0.10);
  const double clamped_force = std::clamp(force_n, 0.5, 3.0);
  const bool closing_gripper = clamped_width < 0.01;
  const double width_tolerance = clamped_width < 0.01 ? 0.005 : 0.02;
  const double joint_position = 0.5 * clamped_width;

  trajectory_msgs::msg::JointTrajectory trajectory;
  trajectory.header.stamp = now();
  trajectory.joint_names = {"gripper_joint1", "gripper_joint2"};
  trajectory.points.resize(1);
  trajectory.points[0].positions = {joint_position, -joint_position};
  trajectory.points[0].time_from_start = rclcpp::Duration::from_seconds(0.8);

  gripper_trajectory_pub_->publish(trajectory);

  sensor_msgs::msg::JointState msg;
  msg.name = {"gripper"};
  msg.position = {clamped_width};
  msg.effort = {clamped_force};

  // Repeat a few times because the official driver consumes JointState as a command stream.
  for (int i = 0; i < 5; ++i) {
    msg.header.stamp = now();
    gripper_pub_->publish(msg);
    rclcpp::sleep_for(std::chrono::milliseconds(60));
  }

  if (!rclcpp::ok()) {
    if (failure_reason) {
      *failure_reason = "rclcpp not ok while publishing gripper command";
    }
    return false;
  }
  RCLCPP_INFO(
    get_logger(),
    "已发送夹爪命令: width=%.3f m force=%.2f N",
    clamped_width,
    clamped_force);

  const auto deadline = now() + rclcpp::Duration::from_seconds(2.0);
  while (rclcpp::ok() && now() < deadline) {
    const auto status = get_latest_gripper_status();
    if (status) {
      if (closing_gripper && status->width <= params_.gripper_open_width_m - 0.01) {
        RCLCPP_INFO(
          get_logger(),
          "夹爪闭合已接触/夹持: command=%.3f actual=%.4f",
          clamped_width,
          status->width);
        return true;
      }
      if (!closing_gripper && std::abs(status->width - clamped_width) <= width_tolerance) {
        RCLCPP_INFO(
          get_logger(),
          "夹爪已到位: target=%.3f actual=%.4f tol=%.4f",
          clamped_width,
          status->width,
          width_tolerance);
        return true;
      }
    }
    rclcpp::sleep_for(std::chrono::milliseconds(50));
  }

  const auto status = get_latest_gripper_status();
  if (closing_gripper && status) {
    RCLCPP_WARN(
      get_logger(),
      "夹爪闭合未到 0，但认为已夹到物体并继续: command=%.3f actual=%.4f",
      clamped_width,
      status->width);
    return true;
  }
  if (failure_reason) {
    if (status) {
      std::ostringstream stream;
      stream << "gripper width not reached target"
             << " target=" << clamped_width
             << " actual=" << status->width
             << " tolerance=" << width_tolerance;
      *failure_reason = stream.str();
    } else {
      *failure_reason = "no gripper status feedback received";
    }
  }
  return false;
}

bool ArucoGraspExecutor::publish_base_scan_command(std::string * failure_reason)
{
  const auto current_time = now();
  if (
    last_base_scan_command_time_.nanoseconds() != 0 &&
    (current_time - last_base_scan_command_time_).seconds() <
    params_.base_scan_command_interval_s)
  {
    return true;
  }
  if (
    last_base_scan_motion_done_time_.nanoseconds() != 0 &&
    (current_time - last_base_scan_motion_done_time_).seconds() < params_.base_scan_settle_s)
  {
    return true;
  }

  sensor_msgs::msg::JointState::ConstSharedPtr feedback;
  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    feedback = latest_feedback_joint_states_;
  }
  if (!feedback) {
    if (failure_reason) {
      *failure_reason = "waiting for feedback joint states";
    }
    return false;
  }

  const std::vector<std::string> arm_joint_names = {
    "joint1", "joint2", "joint3", "joint4", "joint5", "joint6"};
  std::map<std::string, double> feedback_joint_positions;
  for (size_t i = 0; i < feedback->name.size() && i < feedback->position.size(); ++i) {
    feedback_joint_positions[feedback->name[i]] = feedback->position[i];
  }

  std::map<std::string, double> arm_joint_positions;
  for (const auto & joint_name : arm_joint_names) {
    const auto joint_position = feedback_joint_positions.find(joint_name);
    if (joint_position == feedback_joint_positions.end()) {
      if (failure_reason) {
        *failure_reason = "feedback missing " + joint_name;
      }
      return false;
    }
    arm_joint_positions[joint_name] = joint_position->second;
  }

  if (!base_scan_target_initialized_) {
    const auto current_joint = arm_joint_positions.find(params_.base_scan_joint_name);
    if (current_joint == arm_joint_positions.end()) {
      if (failure_reason) {
        *failure_reason = "feedback missing scan joint " + params_.base_scan_joint_name;
      }
      return false;
    }
    base_scan_target_rad_ = std::clamp(
      current_joint->second,
      params_.base_scan_min_rad,
      params_.base_scan_max_rad);
    base_scan_direction_ = params_.base_scan_initial_direction >= 0.0 ? 1.0 : -1.0;
    base_scan_target_initialized_ = true;
  }

  base_scan_target_rad_ += base_scan_direction_ * params_.base_scan_step_rad;
  if (base_scan_target_rad_ > params_.base_scan_max_rad) {
    base_scan_target_rad_ = params_.base_scan_max_rad;
    base_scan_direction_ = -1.0;
  } else if (base_scan_target_rad_ < params_.base_scan_min_rad) {
    base_scan_target_rad_ = params_.base_scan_min_rad;
    base_scan_direction_ = 1.0;
  }

  auto target_joint_positions = arm_joint_positions;
  target_joint_positions[params_.base_scan_joint_name] = base_scan_target_rad_;

  move_group_->clearPoseTargets();
  move_group_->clearPathConstraints();
  moveit_msgs::msg::RobotState start_state;
  start_state.joint_state.header.stamp = now();
  for (const auto & joint_name : arm_joint_names) {
    start_state.joint_state.name.push_back(joint_name);
    start_state.joint_state.position.push_back(arm_joint_positions[joint_name]);
  }
  move_group_->setStartState(start_state);
  if (!move_group_->setJointValueTarget(target_joint_positions)) {
    if (failure_reason) {
      *failure_reason = "failed to set base scan joint target";
    }
    return false;
  }

  moveit::planning_interface::MoveGroupInterface::Plan plan;
  const auto plan_result = move_group_->plan(plan);
  if (plan_result != moveit::core::MoveItErrorCode::SUCCESS) {
    if (failure_reason) {
      *failure_reason = "base scan moveit plan failed";
    }
    return false;
  }
  const auto execute_result = move_group_->execute(plan);
  if (execute_result != moveit::core::MoveItErrorCode::SUCCESS) {
    if (failure_reason) {
      *failure_reason = "base scan moveit execution failed";
    }
    return false;
  }
  RCLCPP_INFO(
    get_logger(),
    "环视扫描已执行: %s=%.3f",
    params_.base_scan_joint_name.c_str(),
    base_scan_target_rad_);
  last_base_scan_command_time_ = current_time;
  last_base_scan_motion_done_time_ = now();
  return true;
}

void ArucoGraspExecutor::hold_current_arm_joints()
{
  move_group_->stop();
}

bool ArucoGraspExecutor::return_home(std::string * failure_reason)
{
  std::string plan_failure;
  if (plan_and_execute_pose(pose_from_xyzrpy(params_.home_pose), &plan_failure)) {
    RCLCPP_INFO(get_logger(), "已回到 YAML home_pose 待机位");
    return true;
  }
  if (failure_reason) {
    *failure_reason = "failed to return home_pose: " + plan_failure;
  }
  return false;
}

void ArucoGraspExecutor::update_table_collision_object()
{
  moveit_msgs::msg::CollisionObject collision_object;
  collision_object.header.frame_id = params_.base_frame;
  collision_object.id = "table";

  shape_msgs::msg::SolidPrimitive primitive;
  primitive.type = primitive.BOX;
  primitive.dimensions = {
    params_.table_size[0],
    params_.table_size[1],
    params_.table_size[2]
  };

  geometry_msgs::msg::Pose pose;
  pose.orientation.w = 1.0;
  pose.position.x = 0.5 * (params_.workspace_min[0] + params_.workspace_max[0]);
  pose.position.y = 0.5 * (params_.workspace_min[1] + params_.workspace_max[1]);
  pose.position.z = params_.table_height - (params_.table_size[2] * 0.5);

  collision_object.primitives.push_back(primitive);
  collision_object.primitive_poses.push_back(pose);
  collision_object.operation = collision_object.ADD;

  planning_scene_interface_.applyCollisionObject(collision_object);
}

visualization_msgs::msg::MarkerArray ArucoGraspExecutor::build_debug_markers(
  const std::vector<DetectedCandidate> & candidates,
  const std::optional<DetectedCandidate> & selected) const
{
  visualization_msgs::msg::MarkerArray array;
  int id = 0;
  for (const auto & candidate : candidates) {
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = params_.base_frame;
    marker.header.stamp = now();
    marker.ns = "aruco_candidates";
    marker.id = id++;
    marker.type = visualization_msgs::msg::Marker::ARROW;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose.position.x = candidate.center_base.x();
    marker.pose.position.y = candidate.center_base.y();
    marker.pose.position.z = candidate.center_base.z();
    marker.scale.x = 0.08;
    marker.scale.y = 0.01;
    marker.scale.z = 0.01;
    marker.color.a = 0.9;
    marker.color.r = candidate.valid ? 0.1F : 0.8F;
    marker.color.g = candidate.valid ? 0.8F : 0.1F;
    marker.color.b = 0.1F;
    const auto pose =
      candidate.valid ? candidate.pose_result.grasp_pose : Eigen::Isometry3d::Identity();
    marker.pose = candidate.valid ? to_pose_msg(pose) : geometry_msgs::msg::Pose();
    marker.pose.orientation.w = candidate.valid ? marker.pose.orientation.w : 1.0;
    array.markers.push_back(marker);
  }

  if (selected) {
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = params_.base_frame;
    marker.header.stamp = now();
    marker.ns = "aruco_selected";
    marker.id = 1000;
    marker.type = visualization_msgs::msg::Marker::SPHERE;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose.position.x = selected->center_base.x();
    marker.pose.position.y = selected->center_base.y();
    marker.pose.position.z = selected->center_base.z();
    marker.pose.orientation.w = 1.0;
    marker.scale.x = 0.02;
    marker.scale.y = 0.02;
    marker.scale.z = 0.02;
    marker.color.a = 0.95;
    marker.color.r = 0.1F;
    marker.color.g = 0.2F;
    marker.color.b = 1.0F;
    array.markers.push_back(marker);
  }

  return array;
}

msg::ArucoGraspTarget ArucoGraspExecutor::build_target_msg(
  const DetectedCandidate & candidate) const
{
  msg::ArucoGraspTarget msg;
  msg.header.frame_id = params_.base_frame;
  msg.header.stamp = candidate.stamp;
  msg.marker_id = candidate.marker_id;
  msg.dictionary = candidate.dictionary;
  msg.pose = to_pose_msg(candidate.pose_result.grasp_pose);
  msg.pregrasp_pose = to_pose_msg(candidate.pose_result.pregrasp_pose);
  msg.surface_normal.x = candidate.normal_base.x();
  msg.surface_normal.y = candidate.normal_base.y();
  msg.surface_normal.z = candidate.normal_base.z();
  msg.plane_fit_rmse = static_cast<float>(candidate.plane_rmse);
  msg.object_height_m = static_cast<float>(candidate.object_height_m);
  return msg;
}

Eigen::Isometry3d ArucoGraspExecutor::observation_pose() const
{
  return pose_from_xyzrpy(params_.observation_pose);
}

HandeyeTransform ArucoGraspExecutor::load_handeye_transform(const std::string & path) const
{
  std::ifstream stream(path);
  if (!stream.is_open()) {
    throw std::runtime_error("无法打开 handeye 配置文件: " + path);
  }

  nlohmann::json root = nlohmann::json::parse(stream);

  HandeyeTransform handeye;
  handeye.parent_frame = params_.flange_frame;
  handeye.child_frame = root.at("child_frame").get<std::string>();

  const auto & translation = root.at("transform").at("translation_m");
  const auto & quaternion = root.at("transform").at("quaternion_xyzw");
  Eigen::Quaterniond q(
    quaternion.at(3).get<double>(),
    quaternion.at(0).get<double>(),
    quaternion.at(1).get<double>(),
    quaternion.at(2).get<double>());

  handeye.transform = Eigen::Isometry3d::Identity();
  handeye.transform.translation() = Eigen::Vector3d(
    translation.at("x").get<double>(),
    translation.at("y").get<double>(),
    translation.at("z").get<double>());
  handeye.transform.linear() = q.normalized().toRotationMatrix();

  return handeye;
}

Eigen::Isometry3d ArucoGraspExecutor::lookup_transform(
  const std::string & target_frame,
  const std::string & source_frame,
  const rclcpp::Time & stamp) const
{
  const auto transform = tf_buffer_->lookupTransform(
    target_frame, source_frame, stamp, tf2::durationFromSec(0.2));
  return tf2::transformToEigen(transform);
}

std::optional<Eigen::Isometry3d> ArucoGraspExecutor::get_current_tcp_pose(
  std::string * source) const
{
  geometry_msgs::msg::PoseStamped::ConstSharedPtr feedback_pose;
  {
    std::lock_guard<std::mutex> lock(data_mutex_);
    feedback_pose = latest_feedback_tcp_pose_;
  }

  if (!feedback_pose) {
    if (source) {
      *source = "unavailable";
    }
    return std::nullopt;
  }

  const double q_norm =
    std::sqrt(
    feedback_pose->pose.orientation.x * feedback_pose->pose.orientation.x +
    feedback_pose->pose.orientation.y * feedback_pose->pose.orientation.y +
    feedback_pose->pose.orientation.z * feedback_pose->pose.orientation.z +
    feedback_pose->pose.orientation.w * feedback_pose->pose.orientation.w);
  if (q_norm <= 1e-6) {
    if (source) {
      *source = "feedback_tcp_pose_invalid";
    }
    return std::nullopt;
  }

  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.translation() = Eigen::Vector3d(
    feedback_pose->pose.position.x,
    feedback_pose->pose.position.y,
    feedback_pose->pose.position.z);
  pose.linear() = Eigen::Quaterniond(
    feedback_pose->pose.orientation.w,
    feedback_pose->pose.orientation.x,
    feedback_pose->pose.orientation.y,
    feedback_pose->pose.orientation.z).normalized().toRotationMatrix();
  if (source) {
    *source = "feedback_tcp_pose";
  }
  return pose;
}

agx_arm_msgs::msg::GripperStatus::ConstSharedPtr ArucoGraspExecutor::get_latest_gripper_status()
const
{
  std::lock_guard<std::mutex> lock(data_mutex_);
  return latest_gripper_status_;
}

void ArucoGraspExecutor::set_last_detection_status(const std::string & status)
{
  std::lock_guard<std::mutex> lock(data_mutex_);
  last_detection_status_ = status;
}

std::string ArucoGraspExecutor::get_last_detection_status() const
{
  std::lock_guard<std::mutex> lock(data_mutex_);
  return last_detection_status_;
}

geometry_msgs::msg::Pose ArucoGraspExecutor::to_pose_msg(const Eigen::Isometry3d & pose)
{
  geometry_msgs::msg::Pose msg;
  msg.position.x = pose.translation().x();
  msg.position.y = pose.translation().y();
  msg.position.z = pose.translation().z();
  const Eigen::Quaterniond q(pose.rotation());
  msg.orientation.x = q.x();
  msg.orientation.y = q.y();
  msg.orientation.z = q.z();
  msg.orientation.w = q.w();
  return msg;
}

}  // namespace piper_aruco_grasp
