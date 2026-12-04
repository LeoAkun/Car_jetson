#pragma once

#include <Eigen/Geometry>

#include "continuity_offset_release.hpp"

namespace lio_sam
{

inline bool shouldEvaluateMapOdomTarget(
    bool publish_requested,
    bool anchor_accepted,
    bool anchor_already_evaluated)
{
    return publish_requested && anchor_accepted && !anchor_already_evaluated;
}

inline Eigen::Isometry3d mapOdomTargetFromPublishedOdom(
    const Eigen::Isometry3d & mapToChild,
    const Eigen::Isometry3d & odomToChild)
{
    return rigidizedTransform(mapToChild * odomToChild.inverse());
}

}  // namespace lio_sam
