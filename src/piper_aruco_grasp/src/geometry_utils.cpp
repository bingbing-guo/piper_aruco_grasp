// Copyright 2026 fkq

#include "piper_aruco_grasp/geometry_utils.hpp"

#include <Eigen/Eigenvalues>

#include <cmath>
#include <numeric>

namespace piper_aruco_grasp
{

PlaneFitResult fit_plane_svd(
  const std::vector<Eigen::Vector3d> & points,
  const Eigen::Vector3d & camera_origin)
{
  PlaneFitResult result;
  if (points.size() < 3) {
    return result;
  }

  Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
  for (const auto & point : points) {
    centroid += point;
  }
  centroid /= static_cast<double>(points.size());

  Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
  for (const auto & point : points) {
    const Eigen::Vector3d delta = point - centroid;
    covariance += delta * delta.transpose();
  }
  covariance /= static_cast<double>(points.size());

  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(covariance);
  if (solver.info() != Eigen::Success) {
    return result;
  }

  Eigen::Vector3d normal = solver.eigenvectors().col(0).normalized();
  if (normal.dot(camera_origin - centroid) < 0.0) {
    normal = -normal;
  }

  double squared_error = 0.0;
  for (const auto & point : points) {
    const double distance = std::abs(normal.dot(point - centroid));
    squared_error += distance * distance;
  }

  result.success = true;
  result.centroid = centroid;
  result.normal = normal;
  result.rmse = std::sqrt(squared_error / static_cast<double>(points.size()));
  return result;
}

Eigen::Quaterniond orthonormal_basis_to_quaternion(
  const Eigen::Vector3d & x_axis,
  const Eigen::Vector3d & y_axis,
  const Eigen::Vector3d & z_axis)
{
  Eigen::Matrix3d rotation;
  rotation.col(0) = x_axis.normalized();
  rotation.col(1) = y_axis.normalized();
  rotation.col(2) = z_axis.normalized();
  return Eigen::Quaterniond(rotation);
}

PoseComputationResult build_vertical_grasp_poses(
  const Eigen::Vector3d & center,
  const Eigen::Vector3d & surface_normal,
  const Eigen::Vector3d & marker_edge_direction,
  const Eigen::Vector3d & table_up_axis,
  double pregrasp_offset_m,
  double grasp_surface_offset_m,
  double lift_distance_m)
{
  PoseComputationResult result;

  Eigen::Vector3d z_axis = -surface_normal.normalized();
  if (z_axis.norm() < 1e-6) {
    result.error = "surface normal is degenerate";
    return result;
  }

  Eigen::Vector3d x_axis = marker_edge_direction - marker_edge_direction.dot(z_axis) * z_axis;
  if (x_axis.norm() < 1e-6) {
    result.error = "marker edge direction is degenerate";
    return result;
  }
  x_axis.normalize();

  Eigen::Vector3d y_axis = z_axis.cross(x_axis);
  if (y_axis.norm() < 1e-6) {
    result.error = "basis cross product is degenerate";
    return result;
  }
  y_axis.normalize();
  x_axis = y_axis.cross(z_axis).normalized();

  Eigen::Quaterniond orientation = orthonormal_basis_to_quaternion(x_axis, y_axis, z_axis);

  result.grasp_pose = Eigen::Isometry3d::Identity();
  result.grasp_pose.linear() = orientation.toRotationMatrix();
  result.grasp_pose.translation() = center + surface_normal.normalized() * grasp_surface_offset_m;

  result.pregrasp_pose = result.grasp_pose;
  result.pregrasp_pose.translation() =
    center + surface_normal.normalized() * pregrasp_offset_m;

  result.lift_pose = result.grasp_pose;
  result.lift_pose.translation() += table_up_axis.normalized() * lift_distance_m;

  result.success = true;
  return result;
}

CandidateStability evaluate_stability(const std::deque<CandidateSample> & samples)
{
  CandidateStability result;
  if (samples.empty()) {
    return result;
  }

  Eigen::Vector3d mean_position = Eigen::Vector3d::Zero();
  Eigen::Vector3d mean_normal = Eigen::Vector3d::Zero();
  for (const auto & sample : samples) {
    mean_position += sample.position;
    mean_normal += sample.normal.normalized();
  }
  mean_position /= static_cast<double>(samples.size());
  mean_normal.normalize();

  double position_variance = 0.0;
  std::vector<double> angle_errors;
  angle_errors.reserve(samples.size());
  for (const auto & sample : samples) {
    position_variance += (sample.position - mean_position).squaredNorm();
    const double cosine = std::clamp(
      mean_normal.dot(sample.normal.normalized()), -1.0, 1.0);
    angle_errors.push_back(std::acos(cosine) * 180.0 / M_PI);
  }

  const double mean_angle = std::accumulate(angle_errors.begin(), angle_errors.end(), 0.0) /
    static_cast<double>(angle_errors.size());
  double angle_variance = 0.0;
  for (const double angle : angle_errors) {
    angle_variance += (angle - mean_angle) * (angle - mean_angle);
  }
  angle_variance /= static_cast<double>(angle_errors.size());

  result.position_stddev = std::sqrt(position_variance / static_cast<double>(samples.size()));
  result.angle_stddev_deg = std::sqrt(angle_variance);
  result.stable = true;
  return result;
}

double point_segment_distance(
  const Eigen::Vector3d & point_a,
  const Eigen::Vector3d & point_b)
{
  return (point_a - point_b).norm();
}

bool within_workspace(
  const Eigen::Vector3d & point,
  const Eigen::Vector3d & workspace_min,
  const Eigen::Vector3d & workspace_max)
{
  return
    point.x() >= workspace_min.x() && point.x() <= workspace_max.x() &&
    point.y() >= workspace_min.y() && point.y() <= workspace_max.y() &&
    point.z() >= workspace_min.z() && point.z() <= workspace_max.z();
}

}  // namespace piper_aruco_grasp
