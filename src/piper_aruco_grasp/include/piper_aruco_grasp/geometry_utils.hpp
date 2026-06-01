// Copyright 2026 fkq

#pragma once

#include <deque>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <opencv2/core.hpp>

namespace piper_aruco_grasp
{

struct PlaneFitResult
{
  bool success {false};
  Eigen::Vector3d centroid {Eigen::Vector3d::Zero()};
  Eigen::Vector3d normal {Eigen::Vector3d::Zero()};
  double rmse {0.0};
};

struct PoseComputationResult
{
  bool success {false};
  Eigen::Isometry3d grasp_pose {Eigen::Isometry3d::Identity()};
  Eigen::Isometry3d pregrasp_pose {Eigen::Isometry3d::Identity()};
  Eigen::Isometry3d lift_pose {Eigen::Isometry3d::Identity()};
  std::string error;
};

struct CandidateSample
{
  Eigen::Vector3d position {Eigen::Vector3d::Zero()};
  Eigen::Vector3d normal {Eigen::Vector3d::Zero()};
};

struct CandidateStability
{
  bool stable {false};
  double position_stddev {0.0};
  double angle_stddev_deg {0.0};
};

PlaneFitResult fit_plane_svd(
  const std::vector<Eigen::Vector3d> & points,
  const Eigen::Vector3d & camera_origin = Eigen::Vector3d::Zero());

Eigen::Quaterniond orthonormal_basis_to_quaternion(
  const Eigen::Vector3d & x_axis,
  const Eigen::Vector3d & y_axis,
  const Eigen::Vector3d & z_axis);

PoseComputationResult build_vertical_grasp_poses(
  const Eigen::Vector3d & center,
  const Eigen::Vector3d & surface_normal,
  const Eigen::Vector3d & marker_edge_direction,
  const Eigen::Vector3d & table_up_axis,
  double pregrasp_offset_m,
  double grasp_surface_offset_m,
  double lift_distance_m);

CandidateStability evaluate_stability(
  const std::deque<CandidateSample> & samples);

double point_segment_distance(
  const Eigen::Vector3d & point_a,
  const Eigen::Vector3d & point_b);

bool within_workspace(
  const Eigen::Vector3d & point,
  const Eigen::Vector3d & workspace_min,
  const Eigen::Vector3d & workspace_max);

}  // namespace piper_aruco_grasp
