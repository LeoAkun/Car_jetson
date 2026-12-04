#include <cmath>

#include <gtest/gtest.h>

#include "map_odom_target.hpp"

namespace
{

Eigen::Isometry3d pose(double x, double y, double yaw)
{
    Eigen::Isometry3d result = Eigen::Isometry3d::Identity();
    result.translation() = Eigen::Vector3d(x, y, 0.0);
    result.linear() = Eigen::AngleAxisd(
        yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    return result;
}

TEST(MapOdomTarget, ReconstructsOptimizedPoseFromPublishedOdom)
{
    const Eigen::Isometry3d optimized = pose(10.3, -2.1, 0.4);
    const Eigen::Isometry3d publishedOdom = pose(7.8, 1.2, -0.2);

    const Eigen::Isometry3d target =
        lio_sam::mapOdomTargetFromPublishedOdom(
            optimized, publishedOdom);
    const Eigen::Isometry3d reconstructed = target * publishedOdom;

    EXPECT_TRUE(reconstructed.matrix().isApprox(optimized.matrix(), 1e-12));
    EXPECT_TRUE(lio_sam::isRigidTransform(target, 1e-12));
}

TEST(MapOdomTarget, DoesNotUseDivergedInternalReference)
{
    const Eigen::Isometry3d optimized = pose(10.3, 0.0, 0.2);
    const Eigen::Isometry3d publishedOdom = pose(10.0, 0.0, 0.0);
    const Eigen::Isometry3d internalReference = pose(10.3, 0.0, 0.2);

    const Eigen::Isometry3d target =
        lio_sam::mapOdomTargetFromPublishedOdom(
            optimized, publishedOdom);
    const Eigen::Isometry3d oldTarget =
        optimized * internalReference.inverse();

    EXPECT_TRUE((target * publishedOdom).matrix().isApprox(
        optimized.matrix(), 1e-12));
    EXPECT_FALSE((oldTarget * publishedOdom).matrix().isApprox(
        optimized.matrix(), 1e-3));
}

TEST(MapOdomTarget, RejectedAnchorNeverEntersTargetEvaluation)
{
    EXPECT_FALSE(lio_sam::shouldEvaluateMapOdomTarget(true, false, false));
    EXPECT_FALSE(lio_sam::shouldEvaluateMapOdomTarget(true, false, true));
}

TEST(MapOdomTarget, AcceptsOnlyANewRequestedAnchor)
{
    EXPECT_TRUE(lio_sam::shouldEvaluateMapOdomTarget(true, true, false));
    EXPECT_FALSE(lio_sam::shouldEvaluateMapOdomTarget(false, true, false));
    EXPECT_FALSE(lio_sam::shouldEvaluateMapOdomTarget(true, true, true));
}

}  // namespace
