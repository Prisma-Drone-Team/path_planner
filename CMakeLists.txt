cmake_minimum_required(VERSION 3.8)
project(path_planner)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(octomap_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(eigen3_cmake_module REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(octomap REQUIRED)
find_package(ompl REQUIRED)
find_package(fcl REQUIRED)
find_package(Boost REQUIRED COMPONENTS
  chrono
  system 
  thread 
  program_options
)

# Include directories
include_directories(include 
  /opt/ros/humble/include/ompl-1.6
  ${Eigen3_INCLUDE_DIRS}
)

# Add planner library
add_library(path_planner_lib SHARED 
  src/planner.cpp
)

ament_target_dependencies(path_planner_lib 
  Eigen3 
  ompl 
  fcl 
  octomap 
  Boost
)

target_include_directories(path_planner_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/${PROJECT_NAME}>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
  ${Eigen3_INCLUDE_DIRS}
)

target_link_libraries(path_planner_lib 
  Eigen3::Eigen 
  ${OMPL_LIBRARIES} 
  fcl 
  ${OCTOMAP_LIBRARIES}
  Boost::chrono
  Boost::system
  Boost::thread
)

# Add path planner node executable
add_executable(path_planner_node 
  src/path_planner_node.cpp
)

ament_target_dependencies(path_planner_node 
  rclcpp 
  nav_msgs 
  geometry_msgs 
  std_msgs 
  octomap_msgs 
  visualization_msgs
  tf2 
  tf2_ros 
  tf2_geometry_msgs 
  Eigen3 
  ompl 
  fcl 
  octomap 
  Boost
)

target_include_directories(path_planner_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/${PROJECT_NAME}>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
  ${Eigen3_INCLUDE_DIRS}
)

target_link_libraries(path_planner_node 
  path_planner_lib
  Eigen3::Eigen 
  ${OMPL_LIBRARIES} 
  fcl 
  ${OCTOMAP_LIBRARIES}
  Boost::chrono
  Boost::system
  Boost::thread
)

# Add move manager node executable
add_executable(move_manager_node 
  src/move_manager_node.cpp
)

ament_target_dependencies(move_manager_node 
  rclcpp 
  nav_msgs 
  geometry_msgs 
  std_msgs 
  tf2 
  tf2_ros 
  tf2_geometry_msgs
)

target_include_directories(move_manager_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/${PROJECT_NAME}>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)

target_link_libraries(move_manager_node 
  ${geometry_msgs_LIBRARIES}
)

# Install targets
install(TARGETS path_planner_node move_manager_node
  DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS path_planner_lib
  EXPORT export_path_planner_lib
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

# Install include directory
install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION include/${PROJECT_NAME}
)

# Install launch and config files
install(DIRECTORY 
  launch
  config
  rviz
  DESTINATION share/${PROJECT_NAME}
  OPTIONAL
)

# Export information to downstream packages
ament_export_dependencies(
  ament_cmake 
  rclcpp 
  nav_msgs 
  geometry_msgs 
  std_msgs 
  octomap_msgs 
  tf2 
  tf2_ros 
  tf2_geometry_msgs 
  eigen3_cmake_module 
  Eigen3 
  ompl 
  fcl 
  octomap 
  Boost
)

ament_export_targets(export_path_planner_lib HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_libraries(path_planner_lib)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
