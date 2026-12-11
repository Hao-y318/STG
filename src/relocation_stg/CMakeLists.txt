cmake_minimum_required(VERSION 3.8)
project(relocation_stg)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(rclcpp REQUIRED)
find_package(ament_cmake REQUIRED)
find_package(livox_ros_driver2 REQUIRED)

find_package(PCL REQUIRED COMPONENTS common filters io features search kdtree registration)
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(teaserpp REQUIRED)
#find_package(fast_gicp REQUIRED)
find_package(small_gicp CONFIG REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

set(SCANCONTEXT_DIR
  ${CMAKE_CURRENT_SOURCE_DIR}/../scancontext/cpp/module/Scancontext)

add_executable(relocation_stg_node
  src/relocation_stg_node.cpp
  ${SCANCONTEXT_DIR}/Scancontext.cpp
)

target_compile_features(relocation_stg_node PRIVATE cxx_std_17)

ament_target_dependencies(relocation_stg_node 
  rclcpp 
  livox_ros_driver2
  cv_bridge
  pcl_conversions
  geometry_msgs
  sensor_msgs
  std_msgs
)

install(TARGETS relocation_stg_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config launch rviz
  DESTINATION share/${PROJECT_NAME}
)

target_include_directories(relocation_stg_node PRIVATE
  ${PCL_INCLUDE_DIRS}
  ${SCANCONTEXT_DIR}
  ${OpenCV_INCLUDE_DIRS}
)

target_link_libraries(relocation_stg_node
  ${PCL_LIBRARIES}
  ${OpenCV_LIBRARIES}
  Eigen3::Eigen
  teaserpp::teaser_registration
  small_gicp::small_gicp
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
