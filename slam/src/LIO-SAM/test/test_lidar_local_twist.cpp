#include <cmath>

#include <gtest/gtest.h>

#include "continuity_offset_release.hpp"
#include "lidar_local_twist.hpp"

namespace
{

TEST(LidarLocalTwist, ConvertsNavigationVelocityToLidarFrame)
{
    const gtsam::Rot3 navigationFromLidar = gtsam::Rot3::Yaw(M_PI / 2.0);
    const auto twist = lio_sam::lidarLocalTwistAtLidarOrigin(
        gtsam::Vector3(0.0, 1.0, 0.0), navigationFromLidar,
        gtsam::Vector3::Zero(), gtsam::imuBias::ConstantBias(),
        gtsam::Vector3::Zero());

    EXPECT_TRUE(twist.linear.isApprox(gtsam::Vector3(1.0, 0.0, 0.0), 1e-12));
}

TEST(LidarLocalTwist, PreservesReverseDirectionAtTurnedHeading)
{
    const gtsam::Rot3 navigationFromLidar = gtsam::Rot3::Yaw(-M_PI / 3.0);
    const gtsam::Vector3 expectedLocal(-0.5, 0.08, 0.0);
    const auto twist = lio_sam::lidarLocalTwistAtLidarOrigin(
        navigationFromLidar.rotate(expectedLocal), navigationFromLidar,
        gtsam::Vector3(0.0, 0.0, -0.2),
        gtsam::imuBias::ConstantBias(), gtsam::Vector3::Zero());

    EXPECT_TRUE(twist.linear.isApprox(expectedLocal, 1e-12));
    EXPECT_LT(twist.linear.x(), 0.0);

    const Eigen::Isometry3d previous = Eigen::Isometry3d::Identity();
    const Eigen::Isometry3d predicted = lio_sam::predictBoundedPlanarMotion(
        previous, 0.1, twist.linear.x(), twist.linear.y(), twist.angular.z());
    const Eigen::Isometry3d delta = previous.inverse() * predicted;
    EXPECT_LT(delta.translation().x(), 0.0);
    EXPECT_GT(delta.translation().y(), 0.0);
    const double predictedYaw = std::atan2(
        delta.linear()(1, 0), delta.linear()(0, 0));
    EXPECT_LT(predictedYaw, 0.0);
}

TEST(LidarLocalTwist, MovesVelocityFromImuOriginToLidarOrigin)
{
    const auto twist = lio_sam::lidarLocalTwistAtLidarOrigin(
        gtsam::Vector3::Zero(), gtsam::Rot3(),
        gtsam::Vector3(0.0, 0.0, 1.0),
        gtsam::imuBias::ConstantBias(), gtsam::Vector3(0.2, 0.0, 0.0));

    EXPECT_TRUE(twist.linear.isApprox(gtsam::Vector3(0.0, 0.2, 0.0), 1e-12));
}

TEST(LidarLocalTwist, SubtractsGtsamGyroscopeBias)
{
    const gtsam::imuBias::ConstantBias bias(
        gtsam::Vector3::Zero(), gtsam::Vector3(0.0, 0.0, 0.02));
    const auto twist = lio_sam::lidarLocalTwistAtLidarOrigin(
        gtsam::Vector3::Zero(), gtsam::Rot3(),
        gtsam::Vector3(0.0, 0.0, 0.12), bias,
        gtsam::Vector3::Zero());

    EXPECT_NEAR(twist.angular.z(), 0.10, 1e-12);
}

}  // namespace
