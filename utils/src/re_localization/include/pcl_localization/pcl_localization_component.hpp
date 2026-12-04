#include <chrono>
#include <cstdint>
#include <iostream>
#include <map>
#include <memory>
#include <string>
#include <thread>
#include <utility>

#include <pcl/registration/ndt.h>
#include <pcl/registration/gicp.h>

#include <tf2/transform_datatypes.h>
#include <tf2/utils.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_sensor_msgs/tf2_sensor_msgs.h>
#include <tf2_eigen/tf2_eigen.h>
#include <pcl_conversions/pcl_conversions.h>
#include "lifecycle_msgs/msg/transition.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "multi_map_navigation_msgs/msg/lio_mapping_pose.hpp"
#include "multi_map_navigation_msgs/msg/localization_result.hpp"
#include "multi_map_navigation_msgs/msg/static_map_constraint.hpp"

#include <pclomp/ndt_omp.h>
#include <pclomp/ndt_omp_impl.hpp>
#include <pclomp/voxel_grid_covariance_omp.h>
#include <pclomp/voxel_grid_covariance_omp_impl.hpp>
#include <pclomp/gicp_omp.h>
#include <pclomp/gicp_omp_impl.hpp>

#include "pcl_localization/lidar_undistortion.hpp"
#include "re_localization/srv/re_localization.hpp"
#include "re_localization/srv/get_localization_readiness.hpp"
#include "rclcpp/wait_for_message.hpp"
#include "builtin_interfaces/msg/time.hpp"


using namespace std::chrono_literals;

class PCLLocalization : public rclcpp_lifecycle::LifecycleNode
{
public:
void handleLocalizationService(
  
  // 服务相关
  std::shared_ptr<re_localization::srv::ReLocalization::Request> request,
  std::shared_ptr<re_localization::srv::ReLocalization::Response> response);
  rclcpp::Service<re_localization::srv::ReLocalization>::SharedPtr localization_service_;
  rclcpp::Service<re_localization::srv::GetLocalizationReadiness>::SharedPtr readiness_service_;
  
  explicit PCLLocalization(const rclcpp::NodeOptions & options);
  
  using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

  CallbackReturn on_configure(const rclcpp_lifecycle::State &);
  CallbackReturn on_activate(const rclcpp_lifecycle::State &);
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State &);
  CallbackReturn on_cleanup(const rclcpp_lifecycle::State &);
  CallbackReturn on_shutdown(const rclcpp_lifecycle::State & state);
  CallbackReturn on_error(const rclcpp_lifecycle::State & state);

  void initializeParameters();
  void initializeService();
  void initializePubSub();
  void initializeRegistration();
  bool prepareRegistrationTarget(const pcl::PointCloud<pcl::PointXYZI>::Ptr & map_cloud);
  bool registrationTargetReady() const;
  void resetLocalizationState();
  void clearContinuousTrackingData();
  void localizationResultReceived(
    const multi_map_navigation_msgs::msg::LocalizationResult::ConstSharedPtr msg);
  void continuousCloudReceived(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg);
  void mappingPoseReceived(
    const multi_map_navigation_msgs::msg::LioMappingPose::ConstSharedPtr msg);
  void tryPairContinuousObservation(int64_t stamp_ns);
  void trimContinuousCaches();
  void runContinuousMatch();
  void initialPoseReceived(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg);
  void mapReceived(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
  void odomReceived(const nav_msgs::msg::Odometry::ConstSharedPtr msg);
  void imuReceived(const sensor_msgs::msg::Imu::ConstSharedPtr msg);
  void cloudReceived(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg);
  // void gnssReceived();

  tf2_ros::TransformBroadcaster broadcaster_;
  rclcpp::Clock clock_;
  tf2_ros::Buffer tfbuffer_;
  tf2_ros::TransformListener tflistener_;

  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::ConstSharedPtr
    initial_pose_sub_;
  rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr
    pose_pub_;
  rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>::SharedPtr
    path_pub_;
  rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::PointCloud2>::SharedPtr
    initial_map_pub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::ConstSharedPtr
    map_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::ConstSharedPtr
    odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::ConstSharedPtr
    cloud_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::ConstSharedPtr
    imu_sub_;
  rclcpp::Subscription<multi_map_navigation_msgs::msg::LocalizationResult>::ConstSharedPtr
    localization_result_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::ConstSharedPtr
    continuous_cloud_sub_;
  rclcpp::Subscription<multi_map_navigation_msgs::msg::LioMappingPose>::ConstSharedPtr
    mapping_pose_sub_;
  rclcpp_lifecycle::LifecyclePublisher<
    multi_map_navigation_msgs::msg::StaticMapConstraint>::SharedPtr
    static_constraint_pub_;
  rclcpp::TimerBase::SharedPtr continuous_timer_;

  boost::shared_ptr<pcl::Registration<pcl::PointXYZI, pcl::PointXYZI>> registration_;
  pcl::VoxelGrid<pcl::PointXYZI> voxel_grid_filter_;
  geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr corrent_pose_with_cov_stamped_ptr_;
  nav_msgs::msg::Path::SharedPtr path_ptr_;
  sensor_msgs::msg::PointCloud2::ConstSharedPtr last_scan_ptr_;
  sensor_msgs::msg::PointCloud2::ConstSharedPtr topic_map_ptr_;

  bool map_recieved_{false};
  bool initialpose_recieved_{false};
  std::string readiness_message_{"localization lifecycle is not active"};

  // parameters
  std::string global_frame_id_;
  std::string odom_frame_id_;
  std::string base_frame_id_;
  std::string registration_method_;
  double scan_max_range_;
  double scan_min_range_;
  double scan_period_;
  double score_threshold_;
  double ndt_resolution_;
  double ndt_step_size_;
  double transform_epsilon_;
  double voxel_leaf_size_;
  bool use_pcd_map_{false};
  std::string map_path_;
  bool set_initial_pose_{false};
  double initial_pose_x_;
  double initial_pose_y_;
  double initial_pose_z_;
  double initial_pose_qx_;
  double initial_pose_qy_;
  double initial_pose_qz_;
  double initial_pose_qw_;

  bool use_odom_{false};
  double last_odom_received_time_;
  bool use_imu_{false};
  bool enable_debug_{false};

  int ndt_num_threads_{0};

  // imu
  LidarUndistortion lidar_undistortion_;

  std::string lidar_topic_;
  std::string continuous_cloud_topic_;
  std::string mapping_pose_topic_;
  std::string static_constraint_topic_;
  double continuous_match_period_sec_{1.0};

  std::string localization_session_id_;
  std::string map_id_;
  int64_t session_start_ns_{0};

  pcl::PointCloud<pcl::PointXYZI>::Ptr first_cloud_{nullptr};
  bool has_first_cloud_{false};
  std::string cached_session_id_;
  std::string cached_map_id_;
  builtin_interfaces::msg::Time first_cloud_stamp_;
  uint64_t cached_observation_id_{0};
  std::mutex cloud_mutex_;

  struct ContinuousObservation
  {
    int64_t stamp_ns{0};
    sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud;
    multi_map_navigation_msgs::msg::LioMappingPose::ConstSharedPtr mapping_pose;
  };

  static constexpr std::size_t kContinuousCacheSize = 30;
  bool continuous_enabled_{false};
  std::string active_lio_instance_id_;
  uint64_t active_lio_generation_{0};
  int64_t minimum_continuous_stamp_ns_{0};
  int64_t last_processed_continuous_stamp_ns_{0};
  std::map<int64_t, sensor_msgs::msg::PointCloud2::ConstSharedPtr>
    continuous_cloud_cache_;
  std::map<int64_t, multi_map_navigation_msgs::msg::LioMappingPose::ConstSharedPtr>
    mapping_pose_cache_;
  std::shared_ptr<ContinuousObservation> latest_continuous_observation_;
  bool has_last_map_to_lio_map_{false};
  Eigen::Matrix4d last_map_to_lio_map_{Eigen::Matrix4d::Identity()};
};
