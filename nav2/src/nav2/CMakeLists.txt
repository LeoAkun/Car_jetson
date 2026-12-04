cmake_minimum_required(VERSION 3.8)
project(nav2)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  find_package(nav2_costmap_2d REQUIRED)
  find_package(rclcpp REQUIRED)

  # Test-only host for two lifecycle costmaps.  The stock standalone
  # executable hard-codes /costmap/costmap and therefore cannot represent
  # the production local/global pair in the isolation test.
  add_executable(
    pothole_costmap_test_host
    test/pothole_costmap_test_host.cpp
  )
  ament_target_dependencies(
    pothole_costmap_test_host
    nav2_costmap_2d
    rclcpp
  )
  install(TARGETS pothole_costmap_test_host DESTINATION lib/${PROJECT_NAME})

  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

install(DIRECTORY launch config src
DESTINATION share/${PROJECT_NAME}
)

ament_package()
