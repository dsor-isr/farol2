cmake_minimum_required(VERSION 3.8)
project(farol2_planning)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(Boost REQUIRED)
find_package(farol2_inner_loop REQUIRED)
find_package(farol2_interfaces REQUIRED)
find_package(farol2_utils REQUIRED)
find_package(eigen3_cmake_module REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(rosidl_default_generators REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

# Collect all .msg and .srv files
file(GLOB MSG_FILES RELATIVE ${CMAKE_CURRENT_SOURCE_DIR} "msg/*.msg")
file(GLOB SRV_FILES RELATIVE ${CMAKE_CURRENT_SOURCE_DIR} "srv/*.srv")

# Generate messages and services
rosidl_generate_interfaces(${PROJECT_NAME}
  ${MSG_FILES}
  ${SRV_FILES}
  DEPENDENCIES std_msgs
)

ament_export_dependencies(rosidl_default_runtime)

add_executable(path_node
  # ROS Files
  src/ros/PathNode.cpp
  src/ros/PathServices.cpp

  # Speed Profiles Library files
  src/algorithms/speed_profiles/Speed.cpp
  src/algorithms/speed_profiles/ConstRabbitSpeed.cpp
  src/algorithms/speed_profiles/ConstVehicleSpeed.cpp
   
  # Path Library files
  src/algorithms/path_sections/Arc2D.cpp
  src/algorithms/path_sections/Circle2D.cpp
  src/algorithms/path_sections/Bernoulli.cpp
  src/algorithms/path_sections/Line.cpp
  src/algorithms/path_sections/PathSection.cpp
  src/algorithms/path_sections/Polynomial5.cpp
  src/algorithms/path_sections/Sinusoid2D.cpp
  src/algorithms/Path.cpp
)

ament_target_dependencies(
  path_node
  rclcpp
  std_msgs
  farol2_interfaces
  farol2_utils
  Eigen3
)
# Link generated service types
rosidl_get_typesupport_target(cpp_typesupport_target "${PROJECT_NAME}" "rosidl_typesupport_cpp")
target_link_libraries(path_node "${cpp_typesupport_target}")

add_executable(console_parser_node src/console_parser/console_parser.cpp)
ament_target_dependencies(console_parser_node
  rclcpp std_msgs std_srvs geometry_msgs farol2_interfaces farol2_utils Eigen3)
target_include_directories(console_parser_node PRIVATE include/console_parser)
target_link_libraries(console_parser_node "${cpp_typesupport_target}" Eigen3::Eigen Boost::boost)
target_compile_features(console_parser_node PUBLIC cxx_std_17)

add_executable(vertical_manager_node src/vertical_manager/vertical_manager_node.cpp)
ament_target_dependencies(vertical_manager_node
  rclcpp std_msgs std_srvs farol2_interfaces farol2_inner_loop)
target_link_libraries(vertical_manager_node "${cpp_typesupport_target}")
target_compile_features(vertical_manager_node PUBLIC cxx_std_17)

target_include_directories(path_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/ros>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/algorithms>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/algorithms/path_sections>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/algorithms/speed_profiles>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
  
target_compile_features(path_node PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
  
install(TARGETS
  path_node
  console_parser_node
  vertical_manager_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config docs
  DESTINATION share/${PROJECT_NAME}
)

install(FILES README.md DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_vertical_manager_launch.py TIMEOUT 90
    ARGS "node_executable:=$<TARGET_FILE:vertical_manager_node>")
  add_launch_test(test/test_path_node_launch.py TIMEOUT 60
    ARGS "node_executable:=$<TARGET_FILE:path_node>")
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
