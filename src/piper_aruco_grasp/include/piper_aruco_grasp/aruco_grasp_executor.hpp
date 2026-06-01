// Copyright 2026 fkq

#pragma once

#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cv_bridge/cv_bridge.h>
#include <image_geometry/pinhole_camera_model.h>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <opencv2/aruco.hpp>
#include <agx_arm_msgs/msg/gripper_status.hpp>
#include <orbbec_camera_msgs/msg/extrinsics.hpp>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>
#include <visualization_msgs/msg/marker_array.hpp>

#include "piper_aruco_grasp/geometry_utils.hpp"
#include "piper_aruco_grasp/msg/aruco_grasp_target.hpp"
#include "piper_aruco_grasp/srv/grab_nearest_aruco.hpp"

namespace piper_aruco_grasp
{

struct HandeyeTransform
{
  std::string parent_frame;
  std::string child_frame;
  Eigen::Isometry3d transform {Eigen::Isometry3d::Identity()};
};

struct DetectedCandidate
{
  int marker_id {0};
  std::string dictionary;
  rclcpp::Time stamp;
  Eigen::Vector3d center_camera {Eigen::Vector3d::Zero()};
  Eigen::Vector3d edge_direction_camera {Eigen::Vector3d::Zero()};
  Eigen::Vector3d normal_camera {Eigen::Vector3d::Zero()};
  Eigen::Vector3d center_base {Eigen::Vector3d::Zero()};
  Eigen::Vector3d normal_base {Eigen::Vector3d::Zero()};
  Eigen::Vector3d edge_direction_base {Eigen::Vector3d::Zero()};
  double plane_rmse {0.0};
  double object_height_m {0.0};
  PoseComputationResult pose_result;
  bool valid {false};
  std::string reject_reason;
};

class ArucoGraspExecutor : public rclcpp::Node
{
public:
  explicit ArucoGraspExecutor(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  void initialize();

private:
  struct Parameters
  {
    std::string aruco_dictionary {"DICT_4X4_50"};
    std::string color_topic {"/camera/color/image_raw"};
    std::string color_camera_info_topic {"/camera/color/camera_info"};
    std::string depth_topic {"/camera/depth/image_raw"};
    std::string depth_camera_info_topic {"/camera/depth/camera_info"};
    std::string depth_to_color_extrinsics_topic {"/camera/depth_to_color"};
    bool depth_registered_to_color {false};
    std::string handeye_config_path;
    std::string base_frame {"base_link"};
    std::string flange_frame {"link6"};
    std::string camera_frame {"camera_color_optical_frame"};
    std::string depth_camera_frame {"camera_depth_optical_frame"};
    std::string move_group_name {"arm"};
    std::string ee_link {"tcp_link"};
    std::vector<double> observation_pose;
    std::vector<double> workspace_min;
    std::vector<double> workspace_max;
    std::vector<double> table_size;
    std::vector<double> home_pose;
    double table_height {0.0};
    double table_thickness {0.04};
    double depth_min {0.05};
    double depth_max {1.5};
    double pregrasp_offset_m {0.06};
    double grasp_surface_offset_m {0.01};
    double lift_distance_m {0.08};
    double release_after_lift_delay_s {3.0};
    bool require_gripper_open_feedback {false};
    bool require_gripper_release_feedback {false};
    double gripper_open_width_m {0.07};
    double gripper_close_width_m {0.0};
    double gripper_force_n {1.5};
    double max_surface_tilt_deg {30.0};
    int stable_frame_count {5};
    double stable_pos_std_m {0.005};
    double stable_angle_std_deg {5.0};
    double inward_mask_scale {0.9};
    double min_object_height_m {0.015};
    int min_plane_points {80};
    std::string control_joint_topic {"/control/joint_states"};
    std::string feedback_joint_states_topic {"/feedback/joint_states"};
    std::string base_scan_joint_command_topic {"/control/move_j"};
    std::string gripper_trajectory_topic {"/gripper_controller/joint_trajectory"};
    std::string feedback_tcp_pose_topic {"/feedback/tcp_pose"};
    std::string feedback_gripper_status_topic {"/feedback/gripper_status"};
    bool enable_base_scan {false};
    std::string base_scan_joint_name {"joint1"};
    double base_scan_min_rad {-0.8};
    double base_scan_max_rad {0.8};
    double base_scan_step_rad {0.08};
    double base_scan_initial_direction {-1.0};
    double base_scan_command_interval_s {0.35};
    double base_scan_settle_s {1.5};
    double base_scan_wait_timeout_s {20.0};
  };

  void declare_and_load_parameters();
  void validate_parameters() const;
  void setup_ros_interfaces();
  void initialize_moveit();
  void publish_handeye_static_tf();
  void debug_detection_timer_callback();

  void color_callback(const sensor_msgs::msg::Image::ConstSharedPtr msg);
  void depth_callback(const sensor_msgs::msg::Image::ConstSharedPtr msg);
  void color_camera_info_callback(const sensor_msgs::msg::CameraInfo::ConstSharedPtr msg);
  void depth_camera_info_callback(const sensor_msgs::msg::CameraInfo::ConstSharedPtr msg);
  void depth_to_color_extrinsics_callback(
    const orbbec_camera_msgs::msg::Extrinsics::ConstSharedPtr msg);
  void feedback_tcp_pose_callback(const geometry_msgs::msg::PoseStamped::ConstSharedPtr msg);
  void feedback_gripper_status_callback(
    const agx_arm_msgs::msg::GripperStatus::ConstSharedPtr msg);
  void feedback_joint_states_callback(const sensor_msgs::msg::JointState::ConstSharedPtr msg);

  void move_to_observation(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response);
  void grab_nearest(
    const std::shared_ptr<srv::GrabNearestAruco::Request> request,
    std::shared_ptr<srv::GrabNearestAruco::Response> response);

  std::vector<DetectedCandidate> detect_candidates_locked();
  std::optional<DetectedCandidate> select_best_candidate(
    const std::vector<DetectedCandidate> & candidates,
    std::string * failure_reason = nullptr);
  std::optional<DetectedCandidate> wait_for_stable_candidate(std::string * failure_reason);

  std::optional<DetectedCandidate> build_candidate(
    int marker_id,
    const std::vector<cv::Point2f> & corners,
    const cv::Mat & color_image,
    const cv::Mat & depth_image,
    const image_geometry::PinholeCameraModel & color_camera_model,
    const image_geometry::PinholeCameraModel & depth_camera_model,
    bool depth_registered_to_color,
    const Eigen::Isometry3d & depth_to_color_transform,
    const rclcpp::Time & stamp) const;

  std::vector<Eigen::Vector3d> collect_depth_points(
    const std::vector<cv::Point2f> & corners,
    const cv::Size & color_image_size,
    const cv::Mat & depth_image,
    const image_geometry::PinholeCameraModel & color_camera_model,
    const image_geometry::PinholeCameraModel & depth_camera_model,
    bool depth_registered_to_color,
    const Eigen::Isometry3d & depth_to_color_transform) const;
  std::vector<Eigen::Vector3d> fallback_marker_points(
    const std::vector<cv::Point2f> & corners,
    const cv::Mat & depth_image,
    const image_geometry::PinholeCameraModel & color_camera_model,
    const image_geometry::PinholeCameraModel & depth_camera_model,
    bool depth_registered_to_color,
    const Eigen::Isometry3d & depth_to_color_transform) const;
  std::optional<Eigen::Vector3d> depth_pixel_to_point(
    const cv::Point2f & pixel,
    const cv::Mat & depth_image,
    const image_geometry::PinholeCameraModel & color_camera_model,
    const image_geometry::PinholeCameraModel & depth_camera_model,
    bool depth_registered_to_color,
    const Eigen::Isometry3d & depth_to_color_transform) const;

  bool execute_grasp_sequence(
    const DetectedCandidate & candidate,
    std::string * failure_reason);
  bool plan_and_execute_pose(
    const Eigen::Isometry3d & target_pose,
    std::string * failure_reason);
  bool move_to_observation_pose(std::string * failure_reason);
  bool execute_cartesian_segment(
    const Eigen::Isometry3d & target_pose,
    std::string * failure_reason);
  bool control_gripper(double width_m, double force_n, std::string * failure_reason);
  bool publish_base_scan_command(std::string * failure_reason);
  void hold_current_arm_joints();
  bool return_home(std::string * failure_reason);
  void update_table_collision_object();

  visualization_msgs::msg::MarkerArray build_debug_markers(
    const std::vector<DetectedCandidate> & candidates,
    const std::optional<DetectedCandidate> & selected) const;
  msg::ArucoGraspTarget build_target_msg(const DetectedCandidate & candidate) const;

  Eigen::Isometry3d observation_pose() const;
  HandeyeTransform load_handeye_transform(const std::string & path) const;
  Eigen::Isometry3d lookup_transform(
    const std::string & target_frame,
    const std::string & source_frame,
    const rclcpp::Time & stamp) const;
  std::optional<Eigen::Isometry3d> get_current_tcp_pose(std::string * source = nullptr) const;
  agx_arm_msgs::msg::GripperStatus::ConstSharedPtr get_latest_gripper_status() const;
  void set_last_detection_status(const std::string & status);
  std::string get_last_detection_status() const;
  static geometry_msgs::msg::Pose to_pose_msg(const Eigen::Isometry3d & pose);

  Parameters params_;
  cv::Ptr<cv::aruco::Dictionary> dictionary_;
  cv::Ptr<cv::aruco::DetectorParameters> detector_params_;

  mutable std::mutex data_mutex_;
  sensor_msgs::msg::Image::ConstSharedPtr latest_color_;
  sensor_msgs::msg::Image::ConstSharedPtr latest_depth_;
  sensor_msgs::msg::CameraInfo::ConstSharedPtr latest_color_camera_info_;
  sensor_msgs::msg::CameraInfo::ConstSharedPtr latest_depth_camera_info_;
  orbbec_camera_msgs::msg::Extrinsics::ConstSharedPtr latest_depth_to_color_extrinsics_;
  geometry_msgs::msg::PoseStamped::ConstSharedPtr latest_feedback_tcp_pose_;
  sensor_msgs::msg::JointState::ConstSharedPtr latest_feedback_joint_states_;
  agx_arm_msgs::msg::GripperStatus::ConstSharedPtr latest_gripper_status_;
  image_geometry::PinholeCameraModel color_camera_model_;
  image_geometry::PinholeCameraModel depth_camera_model_;
  bool color_camera_model_ready_ {false};
  bool depth_camera_model_ready_ {false};
  bool depth_to_color_extrinsics_ready_ {false};
  std::string last_detection_status_ {"waiting for perception data"};

  std::map<int, std::deque<CandidateSample>> candidate_history_;
  HandeyeTransform handeye_;

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr color_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr color_camera_info_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr depth_camera_info_sub_;
  rclcpp::Subscription<orbbec_camera_msgs::msg::Extrinsics>::SharedPtr depth_to_color_extrinsics_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr feedback_tcp_pose_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr feedback_joint_states_sub_;
  rclcpp::Subscription<agx_arm_msgs::msg::GripperStatus>::SharedPtr feedback_gripper_status_sub_;
  rclcpp::Publisher<msg::ArucoGraspTarget>::SharedPtr target_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr fresh_joint_states_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr gripper_pub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr base_scan_joint_pub_;
  rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr gripper_trajectory_pub_;
  rclcpp::Service<srv::GrabNearestAruco>::SharedPtr grab_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr move_to_observation_srv_;
  rclcpp::TimerBase::SharedPtr debug_detection_timer_;
  rclcpp::CallbackGroup::SharedPtr sensor_callback_group_;
  rclcpp::CallbackGroup::SharedPtr service_callback_group_;
  rclcpp::CallbackGroup::SharedPtr debug_timer_callback_group_;

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_broadcaster_;

  std::shared_ptr<moveit::planning_interface::MoveGroupInterface> move_group_;
  moveit::planning_interface::PlanningSceneInterface planning_scene_interface_;

  double base_scan_target_rad_ {0.0};
  double base_scan_direction_ {1.0};
  bool base_scan_target_initialized_ {false};
  rclcpp::Time last_base_scan_command_time_ {0, 0, RCL_ROS_TIME};
  rclcpp::Time last_base_scan_motion_done_time_ {0, 0, RCL_ROS_TIME};
};

}  // namespace piper_aruco_grasp
