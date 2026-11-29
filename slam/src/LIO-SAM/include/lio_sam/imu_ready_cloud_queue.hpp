#ifndef LIO_SAM__IMU_READY_CLOUD_QUEUE_HPP_
#define LIO_SAM__IMU_READY_CLOUD_QUEUE_HPP_

#include <cmath>

namespace lio_sam
{

enum class PendingScanDecision
{
    READY,
    WAIT_FOR_IMU,
    DROP_SCAN_TOO_OLD,
    DROP_IMU_EMPTY_TIMEOUT,
    DROP_IMU_START_TIMEOUT,
    DROP_IMU_END_TIMEOUT,
};

inline const char * pendingScanDecisionName(PendingScanDecision decision)
{
    switch (decision)
    {
        case PendingScanDecision::READY:
            return "READY";
        case PendingScanDecision::WAIT_FOR_IMU:
            return "WAIT_FOR_IMU";
        case PendingScanDecision::DROP_SCAN_TOO_OLD:
            return "DROP_SCAN_TOO_OLD";
        case PendingScanDecision::DROP_IMU_EMPTY_TIMEOUT:
            return "DROP_IMU_EMPTY_TIMEOUT";
        case PendingScanDecision::DROP_IMU_START_TIMEOUT:
            return "DROP_IMU_START_TIMEOUT";
        case PendingScanDecision::DROP_IMU_END_TIMEOUT:
            return "DROP_IMU_END_TIMEOUT";
    }
    return "UNKNOWN";
}

inline bool updateMaximumValidRelativeTime(
    double point_time,
    double & maximum_relative_time)
{
    if (!std::isfinite(point_time) || point_time < 0.0)
        return false;
    if (point_time > maximum_relative_time)
        maximum_relative_time = point_time;
    return true;
}

inline PendingScanDecision evaluatePendingScan(
    double scan_start,
    double scan_end,
    bool has_imu,
    double oldest_imu_time,
    double newest_imu_time,
    double queue_wait_ms,
    double scan_age_ms,
    double maximum_queue_age_ms)
{
    if (std::isfinite(scan_age_ms) && scan_age_ms > maximum_queue_age_ms)
        return PendingScanDecision::DROP_SCAN_TOO_OLD;

    const bool wait_expired = queue_wait_ms > maximum_queue_age_ms;
    if (!has_imu)
    {
        return wait_expired ?
            PendingScanDecision::DROP_IMU_EMPTY_TIMEOUT :
            PendingScanDecision::WAIT_FOR_IMU;
    }

    if (oldest_imu_time > scan_start)
    {
        return wait_expired ?
            PendingScanDecision::DROP_IMU_START_TIMEOUT :
            PendingScanDecision::WAIT_FOR_IMU;
    }
    if (newest_imu_time < scan_end)
    {
        return wait_expired ?
            PendingScanDecision::DROP_IMU_END_TIMEOUT :
            PendingScanDecision::WAIT_FOR_IMU;
    }
    return PendingScanDecision::READY;
}

}  // namespace lio_sam

#endif  // LIO_SAM__IMU_READY_CLOUD_QUEUE_HPP_
