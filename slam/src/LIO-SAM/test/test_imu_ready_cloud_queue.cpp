#include <limits>

#include <gtest/gtest.h>

#include "imu_ready_cloud_queue.hpp"

TEST(ImuReadyCloudQueue, UsesMaximumValidPointTime)
{
    double maximum = 0.0;
    EXPECT_TRUE(lio_sam::updateMaximumValidRelativeTime(0.09, maximum));
    EXPECT_TRUE(lio_sam::updateMaximumValidRelativeTime(0.02, maximum));
    EXPECT_TRUE(lio_sam::updateMaximumValidRelativeTime(0.11, maximum));
    EXPECT_FALSE(lio_sam::updateMaximumValidRelativeTime(-0.01, maximum));
    EXPECT_FALSE(lio_sam::updateMaximumValidRelativeTime(
        std::numeric_limits<double>::quiet_NaN(), maximum));
    EXPECT_DOUBLE_EQ(maximum, 0.11);
}

TEST(ImuReadyCloudQueue, ProcessesAsSoonAsImuCoversTheWholeScan)
{
    EXPECT_EQ(
        lio_sam::evaluatePendingScan(
            10.0, 10.1, true, 9.99, 10.1, 5.0, 20.0, 250.0),
        lio_sam::PendingScanDecision::READY);
}

TEST(ImuReadyCloudQueue, WaitsForCrossTopicReorderingWithinBudget)
{
    EXPECT_EQ(
        lio_sam::evaluatePendingScan(
            10.0, 10.1, true, 10.01, 10.2, 20.0, 20.0, 250.0),
        lio_sam::PendingScanDecision::WAIT_FOR_IMU);
    EXPECT_EQ(
        lio_sam::evaluatePendingScan(
            10.0, 10.1, true, 9.99, 10.05, 20.0, 20.0, 250.0),
        lio_sam::PendingScanDecision::WAIT_FOR_IMU);
}

TEST(ImuReadyCloudQueue, ClassifiesCoverageTimeouts)
{
    EXPECT_EQ(
        lio_sam::evaluatePendingScan(
            10.0, 10.1, false, 0.0, 0.0, 251.0, 20.0, 250.0),
        lio_sam::PendingScanDecision::DROP_IMU_EMPTY_TIMEOUT);
    EXPECT_EQ(
        lio_sam::evaluatePendingScan(
            10.0, 10.1, true, 10.01, 10.2, 251.0, 20.0, 250.0),
        lio_sam::PendingScanDecision::DROP_IMU_START_TIMEOUT);
    EXPECT_EQ(
        lio_sam::evaluatePendingScan(
            10.0, 10.1, true, 9.99, 10.05, 251.0, 20.0, 250.0),
        lio_sam::PendingScanDecision::DROP_IMU_END_TIMEOUT);
}

TEST(ImuReadyCloudQueue, DropsAStaleScanBeforeUsingImu)
{
    EXPECT_EQ(
        lio_sam::evaluatePendingScan(
            10.0, 10.1, true, 9.99, 10.2, 5.0, 251.0, 250.0),
        lio_sam::PendingScanDecision::DROP_SCAN_TOO_OLD);
}
