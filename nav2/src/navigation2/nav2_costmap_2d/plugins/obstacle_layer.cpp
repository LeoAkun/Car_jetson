/*********************************************************************
 *
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2008, 2013, Willow Garage, Inc.
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of Willow Garage, Inc. nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *
 * Author: Eitan Marder-Eppstein
 *         David V. Lu!!
 *         Steve Macenski
 *********************************************************************/
#include "nav2_costmap_2d/obstacle_layer.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "pluginlib/class_list_macros.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "nav2_costmap_2d/costmap_math.hpp"

PLUGINLIB_EXPORT_CLASS(nav2_costmap_2d::ObstacleLayer, nav2_costmap_2d::Layer)

using nav2_costmap_2d::NO_INFORMATION;
using nav2_costmap_2d::LETHAL_OBSTACLE;
using nav2_costmap_2d::FREE_SPACE;

using nav2_costmap_2d::ObservationBuffer;
using nav2_costmap_2d::Observation;
using rcl_interfaces::msg::ParameterType;

namespace nav2_costmap_2d
{

ObstacleLayer::~ObstacleLayer()
{
  dyn_params_handler_.reset();
  for (auto & notifier : observation_notifiers_) {
    notifier.reset();
  }
}

void ObstacleLayer::onInitialize()
{
  bool track_unknown_space;
  double transform_tolerance;

  // The topics that we'll subscribe to from the parameter server
  std::string topics_string;

  declareParameter("enabled", rclcpp::ParameterValue(true));
  declareParameter("footprint_clearing_enabled", rclcpp::ParameterValue(true));
  declareParameter("min_obstacle_height", rclcpp::ParameterValue(0.0));
  declareParameter("max_obstacle_height", rclcpp::ParameterValue(2.0));
  declareParameter("combination_method", rclcpp::ParameterValue(1));
  declareParameter("clear_on_toggle", rclcpp::ParameterValue(false));
  declareParameter("preserve_unknown_on_free", rclcpp::ParameterValue(false));
  declareParameter("dirty_bounds_padding", rclcpp::ParameterValue(0.0));
  declareParameter("observation_sources", rclcpp::ParameterValue(std::string("")));

  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error{"Failed to lock node"};
  }

  node->get_parameter(name_ + "." + "enabled", enabled_);
  node->get_parameter(name_ + "." + "footprint_clearing_enabled", footprint_clearing_enabled_);
  node->get_parameter(name_ + "." + "min_obstacle_height", min_obstacle_height_);
  node->get_parameter(name_ + "." + "max_obstacle_height", max_obstacle_height_);
  node->get_parameter(name_ + "." + "combination_method", combination_method_);
  node->get_parameter(name_ + "." + "clear_on_toggle", clear_on_toggle_);
  node->get_parameter(
    name_ + "." + "preserve_unknown_on_free", preserve_unknown_on_free_);
  node->get_parameter(name_ + "." + "dirty_bounds_padding", dirty_bounds_padding_);
  if (!std::isfinite(dirty_bounds_padding_) || dirty_bounds_padding_ < 0.0) {
    throw std::invalid_argument(
            "dirty_bounds_padding must be finite and non-negative");
  }
  node->get_parameter("track_unknown_space", track_unknown_space);
  node->get_parameter("transform_tolerance", transform_tolerance);
  node->get_parameter(name_ + "." + "observation_sources", topics_string);

  dyn_params_handler_ = node->add_on_set_parameters_callback(
    std::bind(
      &ObstacleLayer::dynamicParametersCallback,
      this,
      std::placeholders::_1));

  RCLCPP_INFO(
    logger_,
    "Subscribed to Topics: %s", topics_string.c_str());

  rolling_window_ = layered_costmap_->isRolling();

  if (track_unknown_space) {
    default_value_ = NO_INFORMATION;
  } else {
    default_value_ = FREE_SPACE;
  }

  ObstacleLayer::matchSize();
  current_ = true;
  was_reset_ = false;
  enable_requested_ = enabled_;

  global_frame_ = layered_costmap_->getGlobalFrameID();

  auto sub_opt = rclcpp::SubscriptionOptions();
  sub_opt.callback_group = callback_group_;

  // now we need to split the topics based on whitespace which we can use a stringstream for
  std::stringstream ss(topics_string);

  std::string source;
  while (ss >> source) {
    // get the parameters for the specific topic
    double observation_keep_time, expected_update_rate, min_obstacle_height, max_obstacle_height;
    std::string topic, sensor_frame, data_type;
    bool inf_is_valid, clearing, marking;

    declareParameter(source + "." + "topic", rclcpp::ParameterValue(source));
    declareParameter(source + "." + "sensor_frame", rclcpp::ParameterValue(std::string("")));
    declareParameter(source + "." + "observation_persistence", rclcpp::ParameterValue(0.0));
    declareParameter(source + "." + "expected_update_rate", rclcpp::ParameterValue(0.0));
    declareParameter(source + "." + "data_type", rclcpp::ParameterValue(std::string("LaserScan")));
    declareParameter(source + "." + "min_obstacle_height", rclcpp::ParameterValue(0.0));
    declareParameter(source + "." + "max_obstacle_height", rclcpp::ParameterValue(0.0));
    declareParameter(source + "." + "inf_is_valid", rclcpp::ParameterValue(false));
    declareParameter(source + "." + "marking", rclcpp::ParameterValue(true));
    declareParameter(source + "." + "clearing", rclcpp::ParameterValue(false));
    declareParameter(source + "." + "obstacle_max_range", rclcpp::ParameterValue(2.5));
    declareParameter(source + "." + "obstacle_min_range", rclcpp::ParameterValue(0.0));
    declareParameter(source + "." + "raytrace_max_range", rclcpp::ParameterValue(3.0));
    declareParameter(source + "." + "raytrace_min_range", rclcpp::ParameterValue(0.0));

    node->get_parameter(name_ + "." + source + "." + "topic", topic);
    node->get_parameter(name_ + "." + source + "." + "sensor_frame", sensor_frame);
    node->get_parameter(
      name_ + "." + source + "." + "observation_persistence",
      observation_keep_time);
    node->get_parameter(
      name_ + "." + source + "." + "expected_update_rate",
      expected_update_rate);
    node->get_parameter(name_ + "." + source + "." + "data_type", data_type);
    node->get_parameter(name_ + "." + source + "." + "min_obstacle_height", min_obstacle_height);
    node->get_parameter(name_ + "." + source + "." + "max_obstacle_height", max_obstacle_height);
    node->get_parameter(name_ + "." + source + "." + "inf_is_valid", inf_is_valid);
    node->get_parameter(name_ + "." + source + "." + "marking", marking);
    node->get_parameter(name_ + "." + source + "." + "clearing", clearing);

    if (!(data_type == "PointCloud2" || data_type == "LaserScan")) {
      RCLCPP_FATAL(
        logger_,
        "Only topics that use point cloud2s or laser scans are currently supported");
      throw std::runtime_error(
              "Only topics that use point cloud2s or laser scans are currently supported");
    }

    // get the obstacle range for the sensor
    double obstacle_max_range, obstacle_min_range;
    node->get_parameter(name_ + "." + source + "." + "obstacle_max_range", obstacle_max_range);
    node->get_parameter(name_ + "." + source + "." + "obstacle_min_range", obstacle_min_range);

    // get the raytrace ranges for the sensor
    double raytrace_max_range, raytrace_min_range;
    node->get_parameter(name_ + "." + source + "." + "raytrace_min_range", raytrace_min_range);
    node->get_parameter(name_ + "." + source + "." + "raytrace_max_range", raytrace_max_range);


    RCLCPP_DEBUG(
      logger_,
      "Creating an observation buffer for source %s, topic %s, frame %s",
      source.c_str(), topic.c_str(),
      sensor_frame.c_str());

    // create an observation buffer
    observation_buffers_.push_back(
      std::shared_ptr<ObservationBuffer
      >(
        new ObservationBuffer(
          node, topic, observation_keep_time, expected_update_rate,
          min_obstacle_height,
          max_obstacle_height, obstacle_max_range, obstacle_min_range, raytrace_max_range,
          raytrace_min_range, *tf_,
          global_frame_,
          sensor_frame, tf2::durationFromSec(transform_tolerance))));

    // check if we'll add this buffer to our marking observation buffers
    if (marking) {
      marking_buffers_.push_back(observation_buffers_.back());
    }

    // check if we'll also add this buffer to our clearing observation buffers
    if (clearing) {
      clearing_buffers_.push_back(observation_buffers_.back());
    }

    RCLCPP_DEBUG(
      logger_,
      "Created an observation buffer for source %s, topic %s, global frame: %s, "
      "expected update rate: %.2f, observation persistence: %.2f",
      source.c_str(), topic.c_str(),
      global_frame_.c_str(), expected_update_rate, observation_keep_time);

    rmw_qos_profile_t custom_qos_profile = rmw_qos_profile_sensor_data;
    custom_qos_profile.depth = 50;

    // create a callback for the topic
    if (data_type == "LaserScan") {
      auto sub = std::make_shared<message_filters::Subscriber<sensor_msgs::msg::LaserScan,
          rclcpp_lifecycle::LifecycleNode>>(node, topic, custom_qos_profile, sub_opt);
      sub->unsubscribe();

      // 没有直接使用普通的 ROS 订阅者，需要等待有效tf变换矩阵
      auto filter = std::make_shared<tf2_ros::MessageFilter<sensor_msgs::msg::LaserScan>>(
        *sub, *tf_, global_frame_, 50,
        node->get_node_logging_interface(),
        node->get_node_clock_interface(),
        tf2::durationFromSec(transform_tolerance));

      // inf_is_valid = true
      if (inf_is_valid) {
        filter->registerCallback(
          std::bind(
            &ObstacleLayer::laserScanValidInfCallback, this, std::placeholders::_1,
            observation_buffers_.back()));

      } else {
        filter->registerCallback(
          std::bind(
            &ObstacleLayer::laserScanCallback, this, std::placeholders::_1,
            observation_buffers_.back()));
      }

      observation_subscribers_.push_back(sub);

      observation_notifiers_.push_back(filter);
      observation_notifiers_.back()->setTolerance(rclcpp::Duration::from_seconds(0.05));

    } else {
      auto sub = std::make_shared<message_filters::Subscriber<sensor_msgs::msg::PointCloud2,
          rclcpp_lifecycle::LifecycleNode>>(node, topic, custom_qos_profile, sub_opt);
      sub->unsubscribe();

      if (inf_is_valid) {
        RCLCPP_WARN(
          logger_,
          "obstacle_layer: inf_is_valid option is not applicable to PointCloud observations.");
      }

      auto filter = std::make_shared<tf2_ros::MessageFilter<sensor_msgs::msg::PointCloud2>>(
        *sub, *tf_, global_frame_, 50,
        node->get_node_logging_interface(),
        node->get_node_clock_interface(),
        tf2::durationFromSec(transform_tolerance));

      filter->registerCallback(
        std::bind(
          &ObstacleLayer::pointCloud2Callback, this, std::placeholders::_1,
          observation_buffers_.back()));

      observation_subscribers_.push_back(sub);
      observation_notifiers_.push_back(filter);
    }

    if (sensor_frame != "") {
      std::vector<std::string> target_frames;
      target_frames.push_back(global_frame_);
      target_frames.push_back(sensor_frame);
      observation_notifiers_.back()->setTargetFrames(target_frames);
    }
  }
}

rcl_interfaces::msg::SetParametersResult
ObstacleLayer::dynamicParametersCallback(
  std::vector<rclcpp::Parameter> parameters)
{
  std::lock_guard<Costmap2D::mutex_t> guard(*getMutex());
  rcl_interfaces::msg::SetParametersResult result;

  for (auto parameter : parameters) {
    const auto & param_type = parameter.get_type();
    const auto & param_name = parameter.get_name();

    if (param_type == ParameterType::PARAMETER_DOUBLE) {
      if (param_name == name_ + "." + "min_obstacle_height") {
        min_obstacle_height_ = parameter.as_double();
      } else if (param_name == name_ + "." + "max_obstacle_height") {
        max_obstacle_height_ = parameter.as_double();
      } else if (param_name == name_ + "." + "dirty_bounds_padding") {
        const double requested = parameter.as_double();
        if (!std::isfinite(requested) || requested < 0.0) {
          result.successful = false;
          result.reason = "dirty_bounds_padding must be finite and non-negative";
          return result;
        }
        dirty_bounds_padding_ = requested;
      }
    } else if (param_type == ParameterType::PARAMETER_BOOL) {
      if (param_name == name_ + "." + "enabled") {
        const bool requested = parameter.as_bool();
        if (clear_on_toggle_) {
          if (!requested) {
            enable_requested_ = false;
            if (enabled_) {
              enabled_ = false;
              pending_clear_tiles_.insert(
                dirty_tiles_.begin(), dirty_tiles_.end());
              dirty_tiles_.clear();
              clearObservationBuffers();
              static_marking_observations_.clear();
              static_clearing_observations_.clear();
            }
          } else {
            enable_requested_ = true;
            if (!enabled_ && pending_clear_tiles_.empty()) {
              clearObservationBuffers();
              enabled_ = true;
              enable_requested_ = false;
              current_ = false;
            }
          }
        } else if (enabled_ != requested) {
          enabled_ = requested;
          if (enabled_) {
            current_ = false;
          }
        }
      } else if (param_name == name_ + "." + "footprint_clearing_enabled") {
        footprint_clearing_enabled_ = parameter.as_bool();
      } else if (param_name == name_ + "." + "preserve_unknown_on_free") {
        preserve_unknown_on_free_ = parameter.as_bool();
      }
    } else if (param_type == ParameterType::PARAMETER_INTEGER) {
      if (param_name == name_ + "." + "combination_method") {
        combination_method_ = parameter.as_int();
      }
    }
  }

  result.successful = true;
  return result;
}

// 1.将极坐标下的 2D 激光数组（角度 + 距离）转换为笛卡尔坐标系下的 3D 点云（XYZ）。
// 2.利用刚才等到的 TF 变换，把这些点直接转换到 global_frame_（代价地图坐标系）下。
void
ObstacleLayer::laserScanCallback(
  sensor_msgs::msg::LaserScan::ConstSharedPtr message,
  const std::shared_ptr<nav2_costmap_2d::ObservationBuffer> & buffer)
{

  // project the laser into a point cloud
  sensor_msgs::msg::PointCloud2 cloud;
  cloud.header = message->header;

  // project the scan into a point cloud
  try {
    projector_.transformLaserScanToPointCloud(message->header.frame_id, *message, cloud, *tf_);

  } catch (tf2::TransformException & ex) {
    RCLCPP_WARN(
      logger_,
      "High fidelity enabled, but TF returned a transform exception to frame %s: %s",
      global_frame_.c_str(),
      ex.what());
    projector_.projectLaser(*message, cloud);
  } catch (std::runtime_error & ex) {
    RCLCPP_WARN(
      logger_,
      "transformLaserScanToPointCloud error, it seems the message from laser is malformed."
      " Ignore this message. what(): %s",
      ex.what());
    return;
  }

  // buffer the point cloud
  buffer->lock();
  buffer->bufferCloud(cloud);
  buffer->unlock();
}

// 1.将极坐标下的 2D 激光数组（角度 + 距离）转换为笛卡尔坐标系下的 3D 点云（XYZ）。
// 2.利用刚才等到的 TF 变换，把这些点直接转换到 global_frame_（代价地图坐标系）下。
void
ObstacleLayer::laserScanValidInfCallback(
  sensor_msgs::msg::LaserScan::ConstSharedPtr raw_message,
  const std::shared_ptr<nav2_costmap_2d::ObservationBuffer> & buffer)
{
  // ==【调试插桩1】
  RCLCPP_DEBUG_THROTTLE(
    logger_, *(node_.lock()->get_clock()), 1000,
    "--> [Debug ValidInf] 局部地图收到数据! 坐标系: %s, 点数: %zu",
    raw_message->header.frame_id.c_str(), raw_message->ranges.size());
  // ====

  // 1：深拷贝原始数据
  // Filter positive infinities ("Inf"s) to max_range.
  float epsilon = 0.0001;  // a tenth of a millimeter
  sensor_msgs::msg::LaserScan message = *raw_message;

  // 2：遍历并修正测距数组,如果该数值不是有限值 (即无穷大或 NaN)，并且大于 0 (排除负无穷),将其强行修改为：雷达声明的最大有效量程减去 0.0001
  for (size_t i = 0; i < message.ranges.size(); i++) {
    float range = message.ranges[i];
    if (!std::isfinite(range) && range > 0) {
      message.ranges[i] = message.range_max - epsilon;
    }
  }

  // 3：准备转换为点云
  // project the laser into a point cloud
  sensor_msgs::msg::PointCloud2 cloud;
  cloud.header = message.header;

  // project the scan into a point cloud
  try {
    // 使用 TF 和修改后的 message 将 2D 激光转换为 3D 点云
    projector_.transformLaserScanToPointCloud(message.header.frame_id, message, cloud, *tf_);

    // === 【调试插桩】 ===
    RCLCPP_DEBUG_THROTTLE(
      logger_, *(node_.lock()->get_clock()), 1000,
      "--> [Debug ValidInf] 局部地图 TF 转换成功。");
    // ===

  } catch (tf2::TransformException & ex) {
    RCLCPP_WARN(
      logger_,
      "High fidelity enabled, but TF returned a transform exception to frame %s: %s",
      global_frame_.c_str(), ex.what());
    projector_.projectLaser(message, cloud);
  } catch (std::runtime_error & ex) {
    RCLCPP_WARN(
      logger_,
      "transformLaserScanToPointCloud error, it seems the message from laser is malformed."
      " Ignore this message. what(): %s",
      ex.what());
    return;
  }

  // 4：存入观测缓冲区
  // buffer the point cloud
  buffer->lock();
  buffer->bufferCloud(cloud);
  buffer->unlock();
}

void
ObstacleLayer::pointCloud2Callback(
  sensor_msgs::msg::PointCloud2::ConstSharedPtr message,
  const std::shared_ptr<ObservationBuffer> & buffer)
{
  // buffer the point cloud
  buffer->lock();
  buffer->bufferCloud(*message);
  buffer->unlock();
}

// 更新网格
void
ObstacleLayer::updateBounds(
  double robot_x, double robot_y, double robot_yaw, double * min_x,
  double * min_y, double * max_x, double * max_y)
{
  std::lock_guard<Costmap2D::mutex_t> guard(*getMutex());
  if (rolling_window_) {
    updateOrigin(robot_x - getSizeInMetersX() / 2, robot_y - getSizeInMetersY() / 2);
  }
  if (!enabled_) {
    if (clear_on_toggle_) {
      useExtraBounds(min_x, min_y, max_x, max_y);
      const bool cleared_region = clearNextDirtyRegion(min_x, min_y, max_x, max_y);
      if (pending_clear_tiles_.empty() && enable_requested_) {
        clearObservationBuffers();
        enabled_ = true;
        enable_requested_ = false;
        current_ = false;
      }
      if (cleared_region || enabled_) {
        return;
      }
    }
    return;
  }

  double dirty_min_x = std::numeric_limits<double>::infinity();
  double dirty_min_y = std::numeric_limits<double>::infinity();
  double dirty_max_x = -std::numeric_limits<double>::infinity();
  double dirty_max_y = -std::numeric_limits<double>::infinity();
  double * layer_min_x = clear_on_toggle_ ? &dirty_min_x : min_x;
  double * layer_min_y = clear_on_toggle_ ? &dirty_min_y : min_y;
  double * layer_max_x = clear_on_toggle_ ? &dirty_max_x : max_x;
  double * layer_max_y = clear_on_toggle_ ? &dirty_max_y : max_y;
  useExtraBounds(layer_min_x, layer_min_y, layer_max_x, layer_max_y);

  bool current = true;
  std::vector<Observation> observations, clearing_observations;

  // get the marking observations
  current = current && getMarkingObservations(observations);

  // get the clearing observations
  current = current && getClearingObservations(clearing_observations);

  // update the global current status
  current_ = current;

  // 【调试插桩 3 - 准备变量】
  size_t total_points = 0;
  size_t dropped_by_height = 0;
  size_t dropped_by_dist = 0;
  size_t marked_points = 0;

  // 清理点云
  // raytrace freespace
  for (unsigned int i = 0; i < clearing_observations.size(); ++i) {
    raytraceFreespace(
      clearing_observations[i], layer_min_x, layer_min_y,
      layer_max_x, layer_max_y);
  }

  // 标记致命障碍物
  // place the new obstacles into a priority queue... each with a priority of zero to begin with
  for (std::vector<Observation>::const_iterator it = observations.begin();
    it != observations.end(); ++it)
  {
    const Observation & obs = *it;

    const sensor_msgs::msg::PointCloud2 & cloud = *(obs.cloud_);

    double sq_obstacle_max_range = obs.obstacle_max_range_ * obs.obstacle_max_range_;
    double sq_obstacle_min_range = obs.obstacle_min_range_ * obs.obstacle_min_range_;

    sensor_msgs::PointCloud2ConstIterator<float> iter_x(cloud, "x");
    sensor_msgs::PointCloud2ConstIterator<float> iter_y(cloud, "y");
    sensor_msgs::PointCloud2ConstIterator<float> iter_z(cloud, "z");

    for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z) {
      ++total_points;
      double px = *iter_x, py = *iter_y, pz = *iter_z;

      // if the obstacle is too low, we won't add it
      if (pz < min_obstacle_height_) {
        RCLCPP_DEBUG(logger_, "The point is too low");
        dropped_by_height++; // 【调试插桩】
        continue;
      }

      // if the obstacle is too high or too far away from the robot we won't add it
      if (pz > max_obstacle_height_) {
        RCLCPP_DEBUG(logger_, "The point is too high");
        dropped_by_height++; // 【调试插桩】
        continue;
      }

      // compute the squared distance from the hitpoint to the pointcloud's origin
      double sq_dist =
        (px -
        obs.origin_.x) * (px - obs.origin_.x) + (py - obs.origin_.y) * (py - obs.origin_.y) +
        (pz - obs.origin_.z) * (pz - obs.origin_.z);

      // if the point is far enough away... we won't consider it
      if (sq_dist >= sq_obstacle_max_range) {
        RCLCPP_DEBUG(logger_, "The point is too far away");
        dropped_by_dist++; // 【调试插桩：在这里加上距离丢弃计数】
        continue;
      }

      // if the point is too close, do not conisder it
      if (sq_dist < sq_obstacle_min_range) {
        RCLCPP_DEBUG(logger_, "The point is too close");
        dropped_by_dist++;
        continue;
      }

      // now we need to compute the map coordinates for the observation
      unsigned int mx, my;
      if (!worldToMap(px, py, mx, my)) {
        RCLCPP_DEBUG(logger_, "Computing map coords failed");
        dropped_by_dist++; // 【调试插桩：在这里加上距离丢弃计数】
        continue;
      }

      unsigned int index = getIndex(mx, my);
      costmap_[index] = LETHAL_OBSTACLE;
      marked_points++; // 【调试插桩：成功走到最后，标记点数+1】
      touch(px, py, layer_min_x, layer_min_y, layer_max_x, layer_max_y);
    }
  }

  // 【调试插桩 4 - 打印过滤结果】 请加在这个位置（循环结束，updateFootprint之前）
  // =====================================================================
  // 【新代码：无论有没有点，都强制打印当前状态！】
  RCLCPP_DEBUG_THROTTLE(
    logger_, *(node_.lock()->get_clock()), 1000,
    "--> [Debug Bounds] 执行中! clearing_obs(清理包): %zu | marking_obs(标记包): %zu",
    clearing_observations.size(), observations.size());

  if (total_points > 0) {
    RCLCPP_DEBUG_THROTTLE(
      logger_, *(node_.lock()->get_clock()), 1000,
      "    |- [点数统计] 总点数: %zu | 高度丢弃: %zu | 距离丢弃: %zu | 最终标记: %zu",
      total_points, dropped_by_height, dropped_by_dist, marked_points);
  }

  if (total_points == 0 && !observations.empty()) {
    // A current empty PointCloud2 is the normal "no obstacle this frame"
    // message used by optional perception layers.  Keep it observable at
    // debug level without producing a warning every costmap cycle.
    RCLCPP_DEBUG_THROTTLE(
      logger_, *(node_.lock()->get_clock()), 1000,
      "    |- [观测状态] 收到空标记观测；当前帧没有障碍点。");
  } else if (total_points > 0 && marked_points == 0) {
    // An open scene can legitimately have all returns outside the configured
    // obstacle range or map window.  Keep the counters available for focused
    // diagnostics without emitting a warning once per costmap cycle.
    RCLCPP_DEBUG_THROTTLE(
      logger_, *(node_.lock()->get_clock()), 1000,
      "    |- [过滤状态] 收到 %zu 个观测点，本周期没有点进入代价地图。",
      total_points);
  } else if (total_points == 0) {
    RCLCPP_DEBUG_THROTTLE(
      logger_, *(node_.lock()->get_clock()), 1000,
      "    |- [观测状态] 当前没有可用于标记的观测；不据此判定雷达断流。");
  }
  // =====================================================================

  updateFootprint(
    robot_x, robot_y, robot_yaw,
    layer_min_x, layer_min_y, layer_max_x, layer_max_y);
  if (clear_on_toggle_ && std::isfinite(dirty_min_x) &&
    std::isfinite(dirty_min_y) && std::isfinite(dirty_max_x) &&
    std::isfinite(dirty_max_y))
  {
    recordDirtyBounds(dirty_min_x, dirty_min_y, dirty_max_x, dirty_max_y);
    *min_x = std::min(*min_x, dirty_min_x);
    *min_y = std::min(*min_y, dirty_min_y);
    *max_x = std::max(*max_x, dirty_max_x);
    *max_y = std::max(*max_y, dirty_max_y);
  }
}

void
ObstacleLayer::updateFootprint(
  double robot_x, double robot_y, double robot_yaw,
  double * min_x, double * min_y,
  double * max_x,
  double * max_y)
{
  if (!footprint_clearing_enabled_) {return;}
  transformFootprint(robot_x, robot_y, robot_yaw, getFootprint(), transformed_footprint_);

  for (unsigned int i = 0; i < transformed_footprint_.size(); i++) {
    touch(transformed_footprint_[i].x, transformed_footprint_[i].y, min_x, min_y, max_x, max_y);
  }
}

// 叠加代价地图
void
ObstacleLayer::updateCosts(
  nav2_costmap_2d::Costmap2D & master_grid, int min_i, int min_j,
  int max_i,
  int max_j)
{
  std::lock_guard<Costmap2D::mutex_t> guard(*getMutex());
  if (!enabled_) {
    return;
  }

  // if not current due to reset, set current now after clearing
  if (!current_ && was_reset_) {
    was_reset_ = false;
    current_ = true;
  }

  if (footprint_clearing_enabled_) {
    setConvexPolygonCost(transformed_footprint_, nav2_costmap_2d::FREE_SPACE);
  }

  switch (combination_method_) {
    case 0:  // Overwrite
      updateWithOverwrite(master_grid, min_i, min_j, max_i, max_j);
      break;
    case 1:  // Maximum
      if (preserve_unknown_on_free_) {
        updateWithMaxPreservingUnknown(master_grid, min_i, min_j, max_i, max_j);
      } else {
        updateWithMax(master_grid, min_i, min_j, max_i, max_j);
      }
      break;
    default:  // Nothing
      break;
  }
}

void
ObstacleLayer::addStaticObservation(
  nav2_costmap_2d::Observation & obs,
  bool marking, bool clearing)
{
  if (marking) {
    static_marking_observations_.push_back(obs);
  }
  if (clearing) {
    static_clearing_observations_.push_back(obs);
  }
}

void
ObstacleLayer::clearStaticObservations(bool marking, bool clearing)
{
  if (marking) {
    static_marking_observations_.clear();
  }
  if (clearing) {
    static_clearing_observations_.clear();
  }
}

bool
ObstacleLayer::getMarkingObservations(std::vector<Observation> & marking_observations) const
{
  bool current = true;
  // get the marking observations
  for (unsigned int i = 0; i < marking_buffers_.size(); ++i) {
    marking_buffers_[i]->lock();
    marking_buffers_[i]->getObservations(marking_observations);
    current = marking_buffers_[i]->isCurrent() && current;
    marking_buffers_[i]->unlock();
  }
  marking_observations.insert(
    marking_observations.end(),
    static_marking_observations_.begin(), static_marking_observations_.end());
  return current;
}

bool
ObstacleLayer::getClearingObservations(std::vector<Observation> & clearing_observations) const
{
  bool current = true;
  // get the clearing observations
  for (unsigned int i = 0; i < clearing_buffers_.size(); ++i) {
    clearing_buffers_[i]->lock();
    clearing_buffers_[i]->getObservations(clearing_observations);
    current = clearing_buffers_[i]->isCurrent() && current;
    clearing_buffers_[i]->unlock();
  }
  clearing_observations.insert(
    clearing_observations.end(),
    static_clearing_observations_.begin(), static_clearing_observations_.end());
  return current;
}

void
ObstacleLayer::raytraceFreespace(
  const Observation & clearing_observation, double * min_x,
  double * min_y,
  double * max_x,
  double * max_y)
{
  double ox = clearing_observation.origin_.x;
  double oy = clearing_observation.origin_.y;
  const sensor_msgs::msg::PointCloud2 & cloud = *(clearing_observation.cloud_);

  // get the map coordinates of the origin of the sensor
  unsigned int x0, y0;
  if (!worldToMap(ox, oy, x0, y0)) {
    RCLCPP_WARN(
      logger_,
      "Sensor origin at (%.2f, %.2f) is out of map bounds (%.2f, %.2f) to (%.2f, %.2f). "
      "The costmap cannot raytrace for it.",
      ox, oy,
      origin_x_, origin_y_,
      origin_x_ + getSizeInMetersX(), origin_y_ + getSizeInMetersY());
    return;
  }

  // we can pre-compute the enpoints of the map outside of the inner loop... we'll need these later
  double origin_x = origin_x_, origin_y = origin_y_;
  double map_end_x = origin_x + size_x_ * resolution_;
  double map_end_y = origin_y + size_y_ * resolution_;


  touch(ox, oy, min_x, min_y, max_x, max_y);

  // for each point in the cloud, we want to trace a line from the origin
  // and clear obstacles along it
  sensor_msgs::PointCloud2ConstIterator<float> iter_x(cloud, "x");
  sensor_msgs::PointCloud2ConstIterator<float> iter_y(cloud, "y");

  for (; iter_x != iter_x.end(); ++iter_x, ++iter_y) {
    double wx = *iter_x;
    double wy = *iter_y;

    // now we also need to make sure that the enpoint we're raytracing
    // to isn't off the costmap and scale if necessary
    double a = wx - ox;
    double b = wy - oy;

    // the minimum value to raytrace from is the origin
    if (wx < origin_x) {
      double t = (origin_x - ox) / a;
      wx = origin_x;
      wy = oy + b * t;
    }
    if (wy < origin_y) {
      double t = (origin_y - oy) / b;
      wx = ox + a * t;
      wy = origin_y;
    }

    // the maximum value to raytrace to is the end of the map
    if (wx > map_end_x) {
      double t = (map_end_x - ox) / a;
      wx = map_end_x - .001;
      wy = oy + b * t;
    }
    if (wy > map_end_y) {
      double t = (map_end_y - oy) / b;
      wx = ox + a * t;
      wy = map_end_y - .001;
    }

    // now that the vector is scaled correctly... we'll get the map coordinates of its endpoint
    unsigned int x1, y1;

    // check for legality just in case
    if (!worldToMap(wx, wy, x1, y1)) {
      continue;
    }

    unsigned int cell_raytrace_max_range = cellDistance(clearing_observation.raytrace_max_range_);
    unsigned int cell_raytrace_min_range = cellDistance(clearing_observation.raytrace_min_range_);
    MarkCell marker(costmap_, FREE_SPACE);
    // and finally... we can execute our trace to clear obstacles along that line
    raytraceLine(marker, x0, y0, x1, y1, cell_raytrace_max_range, cell_raytrace_min_range);

    updateRaytraceBounds(
      ox, oy, wx, wy, clearing_observation.raytrace_max_range_,
      clearing_observation.raytrace_min_range_, min_x, min_y, max_x,
      max_y);
  }
}

void
ObstacleLayer::activate()
{
  for (auto & notifier : observation_notifiers_) {
    notifier->clear();
  }

  // if we're stopped we need to re-subscribe to topics
  for (unsigned int i = 0; i < observation_subscribers_.size(); ++i) {
    if (observation_subscribers_[i] != NULL) {
      observation_subscribers_[i]->subscribe();
    }
  }
  resetBuffersLastUpdated();
}

void
ObstacleLayer::deactivate()
{
  for (unsigned int i = 0; i < observation_subscribers_.size(); ++i) {
    if (observation_subscribers_[i] != NULL) {
      observation_subscribers_[i]->unsubscribe();
    }
  }
}

void
ObstacleLayer::updateRaytraceBounds(
  double ox, double oy, double wx, double wy, double max_range, double min_range,
  double * min_x, double * min_y, double * max_x, double * max_y)
{
  double dx = wx - ox, dy = wy - oy;
  double full_distance = hypot(dx, dy);
  if (full_distance < min_range) {
    return;
  }
  double scale = std::min(1.0, max_range / full_distance);
  double ex = ox + dx * scale, ey = oy + dy * scale;
  touch(ex, ey, min_x, min_y, max_x, max_y);
}

void
ObstacleLayer::reset()
{
  resetMaps();
  resetBuffersLastUpdated();
  current_ = false;
  was_reset_ = true;
}

void
ObstacleLayer::resetBuffersLastUpdated()
{
  for (unsigned int i = 0; i < observation_buffers_.size(); ++i) {
    if (observation_buffers_[i]) {
      observation_buffers_[i]->resetLastUpdated();
    }
  }
}

void
ObstacleLayer::clearObservationBuffers()
{
  for (const auto & buffer : observation_buffers_) {
    if (buffer) {
      buffer->clearObservations();
    }
  }
}

void
ObstacleLayer::recordDirtyBounds(
  double min_x, double min_y, double max_x, double max_y)
{
  min_x -= dirty_bounds_padding_;
  min_y -= dirty_bounds_padding_;
  max_x += dirty_bounds_padding_;
  max_y += dirty_bounds_padding_;
  const int64_t min_tile_x = static_cast<int64_t>(std::floor(min_x / dirty_tile_size_m_));
  const int64_t min_tile_y = static_cast<int64_t>(std::floor(min_y / dirty_tile_size_m_));
  const int64_t max_tile_x = static_cast<int64_t>(std::floor(max_x / dirty_tile_size_m_));
  const int64_t max_tile_y = static_cast<int64_t>(std::floor(max_y / dirty_tile_size_m_));
  for (int64_t tile_x = min_tile_x; tile_x <= max_tile_x; ++tile_x) {
    for (int64_t tile_y = min_tile_y; tile_y <= max_tile_y; ++tile_y) {
      dirty_tiles_.emplace(tile_x, tile_y);
    }
  }
}

bool
ObstacleLayer::clearNextDirtyRegion(
  double * min_x, double * min_y, double * max_x, double * max_y)
{
  if (pending_clear_tiles_.empty()) {
    return false;
  }

  const auto first = *pending_clear_tiles_.begin();
  const int64_t max_tile_x = first.first + dirty_tiles_per_update_side_ - 1;
  const int64_t max_tile_y = first.second + dirty_tiles_per_update_side_ - 1;
  int64_t region_min_x = first.first;
  int64_t region_min_y = first.second;
  int64_t region_max_x = first.first;
  int64_t region_max_y = first.second;

  for (int64_t tile_x = first.first; tile_x <= max_tile_x; ++tile_x) {
    for (int64_t tile_y = first.second; tile_y <= max_tile_y; ++tile_y) {
      auto tile = pending_clear_tiles_.find({tile_x, tile_y});
      if (tile == pending_clear_tiles_.end()) {
        continue;
      }
      pending_clear_tiles_.erase(tile);
      region_min_x = std::min(region_min_x, tile_x);
      region_min_y = std::min(region_min_y, tile_y);
      region_max_x = std::max(region_max_x, tile_x);
      region_max_y = std::max(region_max_y, tile_y);
    }
  }

  const double map_min_x = getOriginX();
  const double map_min_y = getOriginY();
  const double map_max_x = map_min_x + getSizeInMetersX();
  const double map_max_y = map_min_y + getSizeInMetersY();
  const double clear_min_x = std::max(
    map_min_x, region_min_x * dirty_tile_size_m_);
  const double clear_min_y = std::max(
    map_min_y, region_min_y * dirty_tile_size_m_);
  const double clear_max_x = std::min(
    map_max_x, (region_max_x + 1) * dirty_tile_size_m_);
  const double clear_max_y = std::min(
    map_max_y, (region_max_y + 1) * dirty_tile_size_m_);
  if (clear_min_x >= clear_max_x || clear_min_y >= clear_max_y) {
    return true;
  }

  unsigned int min_mx, min_my, max_mx, max_my;
  if (!worldToMap(clear_min_x, clear_min_y, min_mx, min_my) ||
    !worldToMap(
      clear_max_x - getResolution() * 1.0e-6,
      clear_max_y - getResolution() * 1.0e-6, max_mx, max_my))
  {
    return true;
  }

  resetMapToValue(
    min_mx, min_my, max_mx + 1, max_my + 1, default_value_);
  touch(clear_min_x, clear_min_y, min_x, min_y, max_x, max_y);
  touch(clear_max_x, clear_max_y, min_x, min_y, max_x, max_y);
  return true;
}

void
ObstacleLayer::updateWithMaxPreservingUnknown(
  nav2_costmap_2d::Costmap2D & master_grid,
  int min_i, int min_j, int max_i, int max_j)
{
  unsigned char * master_array = master_grid.getCharMap();
  unsigned int span = master_grid.getSizeInCellsX();
  for (int j = min_j; j < max_j; ++j) {
    unsigned int index = j * span + min_i;
    for (int i = min_i; i < max_i; ++i, ++index) {
      const unsigned char layer_cost = costmap_[index];
      if (layer_cost == NO_INFORMATION) {
        continue;
      }
      const unsigned char master_cost = master_array[index];
      if (master_cost == NO_INFORMATION && layer_cost == FREE_SPACE) {
        continue;
      }
      if (master_cost == NO_INFORMATION || master_cost < layer_cost) {
        master_array[index] = layer_cost;
      }
    }
  }
}

}  // namespace nav2_costmap_2d
