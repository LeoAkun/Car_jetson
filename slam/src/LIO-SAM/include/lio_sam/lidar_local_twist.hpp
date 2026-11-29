#pragma once

#include <gtsam/geometry/Rot3.h>
#include <gtsam/navigation/ImuBias.h>

namespace lio_sam
{

struct LidarLocalTwist
{
    gtsam::Vector3 linear = gtsam::Vector3::Zero();
    gtsam::Vector3 angular = gtsam::Vector3::Zero();
};

inline LidarLocalTwist lidarLocalTwistAtLidarOrigin(
    const gtsam::Vector3 & imuVelocityNavigation,
    const gtsam::Rot3 & navigationFromLidar,
    const gtsam::Vector3 & measuredAngularVelocityLidar,
    const gtsam::imuBias::ConstantBias & imuBias,
    const gtsam::Vector3 & imuToLidarLidar)
{
    LidarLocalTwist result;
    result.angular = imuBias.correctGyroscope(
        measuredAngularVelocityLidar);
    result.linear = navigationFromLidar.unrotate(
        imuVelocityNavigation) + result.angular.cross(imuToLidarLidar);
    return result;
}

}  // namespace lio_sam
