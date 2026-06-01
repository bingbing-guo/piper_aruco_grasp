// Copyright 2026 fkq

#include <gtest/gtest.h>

#include <deque>
#include <vector>

#include "piper_aruco_grasp/geometry_utils.hpp"

using piper_aruco_grasp::CandidateSample;
using piper_aruco_grasp::build_vertical_grasp_poses;
using piper_aruco_grasp::evaluate_stability;
using piper_aruco_grasp::fit_plane_svd;
using piper_aruco_grasp::within_workspace;

TEST(GeometryUtils, FitPlaneSvdFacesCamera)
{
  std::vector<Eigen::Vector3d> points;
  for (int i = 0; i < 10; ++i) {
    for (int j = 0; j < 10; ++j) {
      points.emplace_back(0.2 + i * 0.001, -0.05 + j * 0.001, 0.4);
    }
  }

  const auto result = fit_plane_svd(points, Eigen::Vector3d::Zero());
  ASSERT_TRUE(result.success);
  EXPECT_NEAR(result.centroid.z(), 0.4, 1e-6);
  EXPECT_NEAR(std::abs(result.normal.z()), 1.0, 1e-6);
  EXPECT_LT(result.rmse, 1e-8);
}

TEST(GeometryUtils, BuildVerticalGraspPoseProducesOrthonormalRotation)
{
  const auto result = build_vertical_grasp_poses(
    Eigen::Vector3d(0.3, 0.0, 0.2),
    Eigen::Vector3d(0.0, 0.0, 1.0),
    Eigen::Vector3d(1.0, 0.0, 0.0),
    Eigen::Vector3d(0.0, 0.0, 1.0),
    0.06,
    0.01,
    0.08);
  ASSERT_TRUE(result.success);
  const Eigen::Matrix3d rotation = result.grasp_pose.rotation();
  EXPECT_NEAR((rotation.transpose() * rotation - Eigen::Matrix3d::Identity()).norm(), 0.0, 1e-8);
  EXPECT_NEAR(result.pregrasp_pose.translation().z(), 0.26, 1e-6);
  EXPECT_NEAR(result.grasp_pose.translation().z(), 0.21, 1e-6);
  EXPECT_NEAR(result.lift_pose.translation().z(), 0.29, 1e-6);
}

TEST(GeometryUtils, EvaluateStabilityComputesSmallVariance)
{
  std::deque<CandidateSample> samples;
  samples.push_back({Eigen::Vector3d(0.3, 0.0, 0.2), Eigen::Vector3d(0.0, 0.0, 1.0)});
  samples.push_back({Eigen::Vector3d(0.301, 0.0, 0.2), Eigen::Vector3d(0.0, 0.0, 1.0)});
  samples.push_back({Eigen::Vector3d(0.299, 0.0, 0.2), Eigen::Vector3d(0.0, 0.0, 1.0)});

  const auto result = evaluate_stability(samples);
  EXPECT_TRUE(result.stable);
  EXPECT_LT(result.position_stddev, 0.002);
  EXPECT_LT(result.angle_stddev_deg, 0.01);
}

TEST(GeometryUtils, WorkspaceCheck)
{
  EXPECT_TRUE(
    within_workspace(
      Eigen::Vector3d(0.2, 0.0, 0.1),
      Eigen::Vector3d(0.1, -0.2, 0.0),
      Eigen::Vector3d(0.5, 0.2, 0.3)));
  EXPECT_FALSE(
    within_workspace(
      Eigen::Vector3d(0.7, 0.0, 0.1),
      Eigen::Vector3d(0.1, -0.2, 0.0),
      Eigen::Vector3d(0.5, 0.2, 0.3)));
}
