cmake_minimum_required(VERSION 3.5)
project(lio_sam)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release)
endif()


# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rclpy REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(std_msgs REQUIRED)
find_package(multi_map_navigation_msgs REQUIRED)
find_package(yunle_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(pcl_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_sensor_msgs REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_ros REQUIRED)
set(OpenCV_STATIC ON)
find_package(OpenCV REQUIRED)
find_package(PCL REQUIRED)
find_package(GTSAM REQUIRED)
find_package(Eigen REQUIRED)
find_package(OpenMP REQUIRED)

include_directories(
  include/lio_sam
)

rosidl_generate_interfaces(${PROJECT_NAME} "msg/CloudInfo.msg" "srv/SaveMap.srv" DEPENDENCIES std_msgs sensor_msgs)



rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")

add_library(${PROJECT_NAME}_featureExtraction_component SHARED src/featureExtraction.cpp)
ament_target_dependencies(${PROJECT_NAME}_featureExtraction_component rclcpp rclcpp_components rclpy std_msgs sensor_msgs geometry_msgs nav_msgs pcl_conversions pcl_msgs visualization_msgs tf2 tf2_ros tf2_eigen tf2_sensor_msgs tf2_geometry_msgs OpenCV PCL)
target_link_libraries(${PROJECT_NAME}_featureExtraction_component "${cpp_typesupport_target}")
rclcpp_components_register_node(${PROJECT_NAME}_featureExtraction_component
  PLUGIN "FeatureExtraction"
  EXECUTABLE ${PROJECT_NAME}_featureExtraction)

add_library(${PROJECT_NAME}_imageProjection_component SHARED src/imageProjection.cpp)
ament_target_dependencies(${PROJECT_NAME}_imageProjection_component rclcpp rclcpp_components rclpy std_msgs sensor_msgs geometry_msgs nav_msgs pcl_conversions pcl_msgs visualization_msgs tf2 tf2_ros tf2_eigen tf2_sensor_msgs tf2_geometry_msgs OpenCV PCL)
target_link_libraries(${PROJECT_NAME}_imageProjection_component "${cpp_typesupport_target}")
rclcpp_components_register_node(${PROJECT_NAME}_imageProjection_component
  PLUGIN "ImageProjection"
  EXECUTABLE ${PROJECT_NAME}_imageProjection
  EXECUTOR MultiThreadedExecutor)

add_executable(${PROJECT_NAME}_imuPreintegration src/imuPreintegration.cpp)
ament_target_dependencies(${PROJECT_NAME}_imuPreintegration rclcpp rclpy std_msgs multi_map_navigation_msgs yunle_msgs sensor_msgs geometry_msgs nav_msgs pcl_conversions pcl_msgs visualization_msgs tf2 tf2_ros tf2_eigen tf2_sensor_msgs tf2_geometry_msgs OpenCV PCL GTSAM Eigen)
target_link_libraries(${PROJECT_NAME}_imuPreintegration gtsam "${cpp_typesupport_target}")

add_library(${PROJECT_NAME}_mapOptimization_component SHARED src/mapOptmization.cpp)
ament_target_dependencies(${PROJECT_NAME}_mapOptimization_component rclcpp rclcpp_components rclpy std_msgs multi_map_navigation_msgs sensor_msgs geometry_msgs nav_msgs pcl_conversions pcl_msgs visualization_msgs tf2 tf2_ros tf2_eigen tf2_sensor_msgs tf2_geometry_msgs OpenCV PCL GTSAM)
if (OpenMP_CXX_FOUND)
  target_link_libraries(${PROJECT_NAME}_mapOptimization_component gtsam "${cpp_typesupport_target}" OpenMP::OpenMP_CXX)
else()
  target_link_libraries(${PROJECT_NAME}_mapOptimization_component gtsam "${cpp_typesupport_target}")
endif()
rclcpp_components_register_node(${PROJECT_NAME}_mapOptimization_component
  PLUGIN "mapOptimization"
  EXECUTABLE ${PROJECT_NAME}_mapOptimization)

add_executable(${PROJECT_NAME}_frontend src/frontend_main.cpp)
ament_target_dependencies(${PROJECT_NAME}_frontend rclcpp rclcpp_components)
target_link_libraries(${PROJECT_NAME}_frontend
  ${PROJECT_NAME}_imageProjection_component
  ${PROJECT_NAME}_featureExtraction_component
  ${PROJECT_NAME}_mapOptimization_component)

install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}/
)

install(
  DIRECTORY config
  DESTINATION share/${PROJECT_NAME}/
)

install(
  TARGETS ${PROJECT_NAME}_imuPreintegration
  DESTINATION lib/${PROJECT_NAME}
)

install(
  TARGETS ${PROJECT_NAME}_frontend
  DESTINATION lib/${PROJECT_NAME}
)

install(
  TARGETS
    ${PROJECT_NAME}_imageProjection_component
    ${PROJECT_NAME}_featureExtraction_component
    ${PROJECT_NAME}_mapOptimization_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  DIRECTORY "include/"
  DESTINATION include
)

ament_export_include_directories(include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_vehicle_stationary_history test/test_vehicle_stationary_history.cpp)
  ament_add_gtest(test_continuity_offset_release test/test_continuity_offset_release.cpp)
  ament_add_gtest(test_lidar_local_twist test/test_lidar_local_twist.cpp)
  ament_add_gtest(test_map_odom_target test/test_map_odom_target.cpp)
  ament_add_gtest(test_scan_optimization_state test/test_scan_optimization_state.cpp)
  ament_add_gtest(test_imu_ready_cloud_queue test/test_imu_ready_cloud_queue.cpp)
  target_include_directories(test_continuity_offset_release PRIVATE ${EIGEN_INCLUDE_DIR})
  target_include_directories(test_lidar_local_twist PRIVATE ${EIGEN_INCLUDE_DIR})
  target_link_libraries(test_lidar_local_twist gtsam)
  target_include_directories(test_map_odom_target PRIVATE ${EIGEN_INCLUDE_DIR})
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # uncomment the line when a copyright and license is not present in all source files
  #set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # uncomment the line when this package is not in a git repo
  #set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()

