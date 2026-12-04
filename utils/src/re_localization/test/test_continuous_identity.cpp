#include <gtest/gtest.h>

#include <memory>
#include <string>

#include "lifecycle_msgs/msg/state.hpp"
#include "multi_map_navigation_msgs/msg/lio_mapping_pose.hpp"
#include "multi_map_navigation_msgs/msg/localization_result.hpp"
#include "pcl_localization/pcl_localization_component.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

namespace
{
constexpr int64_t kNanosecondsPerSecond = 1000000000LL;

builtin_interfaces::msg::Time stampFromNanoseconds(int64_t stamp_ns)
{
  builtin_interfaces::msg::Time stamp;
  stamp.sec = static_cast<int32_t>(stamp_ns / kNanosecondsPerSecond);
  stamp.nanosec = static_cast<uint32_t>(stamp_ns % kNanosecondsPerSecond);
  return stamp;
}

multi_map_navigation_msgs::msg::LocalizationResult::SharedPtr localizationResult(
  int64_t stamp_ns)
{
  auto result =
    std::make_shared<multi_map_navigation_msgs::msg::LocalizationResult>();
  result->success = true;
  result->cloud_stamp = stampFromNanoseconds(stamp_ns);
  return result;
}

sensor_msgs::msg::PointCloud2::SharedPtr cloud(int64_t stamp_ns)
{
  auto message = std::make_shared<sensor_msgs::msg::PointCloud2>();
  message->header.stamp = stampFromNanoseconds(stamp_ns);
  return message;
}

multi_map_navigation_msgs::msg::LioMappingPose::SharedPtr mappingPose(
  int64_t stamp_ns, const std::string & instance_id, uint64_t generation)
{
  auto message =
    std::make_shared<multi_map_navigation_msgs::msg::LioMappingPose>();
  message->header.stamp = stampFromNanoseconds(stamp_ns);
  message->instance_id = instance_id;
  message->generation = generation;
  message->pose.orientation.w = 1.0;
  return message;
}

class ContinuousIdentityTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    rclcpp::init(0, nullptr);
  }

  static void TearDownTestSuite()
  {
    rclcpp::shutdown();
  }

  void SetUp() override
  {
    node_ = std::make_shared<PCLLocalization>(rclcpp::NodeOptions());
    ASSERT_EQ(
      node_->configure().id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_INACTIVE);
    ASSERT_EQ(
      node_->activate().id(),
      lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE);
  }

  void TearDown() override
  {
    node_.reset();
  }

  std::shared_ptr<PCLLocalization> node_;
};

TEST_F(ContinuousIdentityTest, ForeignIdentityDoesNotClearCurrentObservations)
{
  node_->localizationResultReceived(localizationResult(100));
  node_->continuousCloudReceived(cloud(200));
  node_->mappingPoseReceived(mappingPose(200, "lio-a", 1));
  ASSERT_NE(node_->latest_continuous_observation_, nullptr);
  ASSERT_EQ(node_->latest_continuous_observation_->stamp_ns, 200);

  node_->continuousCloudReceived(cloud(201));
  node_->mappingPoseReceived(mappingPose(202, "lio-a", 1));
  ASSERT_EQ(node_->continuous_cloud_cache_.count(201), 1U);
  ASSERT_EQ(node_->mapping_pose_cache_.count(202), 1U);

  node_->mappingPoseReceived(mappingPose(203, "lio-b", 2));

  ASSERT_NE(node_->latest_continuous_observation_, nullptr);
  EXPECT_EQ(node_->latest_continuous_observation_->stamp_ns, 200);
  EXPECT_EQ(node_->continuous_cloud_cache_.count(201), 1U);
  EXPECT_EQ(node_->mapping_pose_cache_.count(202), 1U);
  EXPECT_EQ(node_->active_lio_instance_id_, "lio-a");
  EXPECT_EQ(node_->active_lio_generation_, 1U);
}

TEST_F(ContinuousIdentityTest, NewLocalizationResultAllowsNewIdentity)
{
  node_->localizationResultReceived(localizationResult(100));
  node_->mappingPoseReceived(mappingPose(200, "lio-a", 1));
  ASSERT_EQ(node_->active_lio_instance_id_, "lio-a");

  node_->localizationResultReceived(localizationResult(300));

  EXPECT_TRUE(node_->active_lio_instance_id_.empty());
  EXPECT_EQ(node_->active_lio_generation_, 0U);
  EXPECT_TRUE(node_->continuous_cloud_cache_.empty());
  EXPECT_TRUE(node_->mapping_pose_cache_.empty());
  EXPECT_EQ(node_->latest_continuous_observation_, nullptr);

  node_->mappingPoseReceived(mappingPose(301, "lio-b", 2));
  EXPECT_EQ(node_->active_lio_instance_id_, "lio-b");
  EXPECT_EQ(node_->active_lio_generation_, 2U);
}
}  // namespace
