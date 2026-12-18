cmake_minimum_required(VERSION 3.8)
project(farol2_nav)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# --------------------
# Dependencies
# --------------------
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(farol2_interfaces REQUIRED)
find_package(farol2_allocation REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(farol2_utils REQUIRED)

find_library(GEOGRAPHIC_LIB GeographicLib)


# --------------------
# Interfaces (msg/srv)
# --------------------
file(GLOB MSG_FILES CONFIGURE_DEPENDS RELATIVE ${CMAKE_CURRENT_SOURCE_DIR} "msg/*.msg")
file(GLOB SRV_FILES CONFIGURE_DEPENDS RELATIVE ${CMAKE_CURRENT_SOURCE_DIR} "srv/*.srv")

rosidl_generate_interfaces(${PROJECT_NAME}
  ${MSG_FILES}
  ${SRV_FILES}
  DEPENDENCIES std_msgs
)

ament_export_dependencies(rosidl_default_runtime)

# --------------------
# Executables
# --------------------
add_executable(filter_node
  src/filter_node.cpp
  src/filters/sample_and_hold.cpp
  src/filters/current_estimator.cpp
  src/filters/horizontal_ckf.cpp
  src/filters/yaw_rate_ekf.cpp
  src/filters/water_velocity_predictor.cpp
)


ament_target_dependencies(filter_node
  rclcpp
  std_msgs
  sensor_msgs
  geometry_msgs
  tf2
  tf2_eigen
  tf2_geometry_msgs
  tf2_ros
  farol2_interfaces
  farol2_allocation
  farol2_utils
)


# Include dirs
target_include_directories(filter_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}/rosidl_generator_cpp>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)


# C/C++ standard
target_compile_features(filter_node PUBLIC c_std_99 cxx_std_17)

# --------------------
# Link libs (plain signature to match ament)
# --------------------
# Link this package's generated typesupport (needed if you use nav_filters msg/srv types)
rosidl_get_typesupport_target(cpp_typesupport_target "${PROJECT_NAME}" "rosidl_typesupport_cpp")
target_link_libraries(filter_node "${cpp_typesupport_target}" ${GEOGRAPHIC_LIB})

# Eigen
target_link_libraries(filter_node Eigen3::Eigen)

# --------------------
# Install
# --------------------
install(TARGETS
  filter_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config docs
  DESTINATION share/${PROJECT_NAME}
)

install(FILES README.md DESTINATION share/${PROJECT_NAME})

# --------------------
# Testing
# --------------------
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_missing_inputs
    test/test_missing_inputs.cpp
    src/filters/sample_and_hold.cpp
    src/filters/current_estimator.cpp
    src/filters/yaw_rate_ekf.cpp
    src/filters/water_velocity_predictor.cpp
  )
  target_include_directories(test_missing_inputs PRIVATE include)
  target_compile_features(test_missing_inputs PRIVATE cxx_std_17)
  ament_target_dependencies(test_missing_inputs
    rclcpp sensor_msgs geometry_msgs tf2 tf2_eigen tf2_ros
    farol2_interfaces farol2_utils farol2_allocation
  )
  target_link_libraries(test_missing_inputs ${cpp_typesupport_target} ${GEOGRAPHIC_LIB} Eigen3::Eigen)
  ament_add_gtest(test_horizontal_ckf
    test/test_horizontal_ckf.cpp
    src/filters/horizontal_ckf.cpp
    src/filters/sample_and_hold.cpp
    src/filters/water_velocity_predictor.cpp
  )
  target_include_directories(test_horizontal_ckf PRIVATE include)
  target_compile_features(test_horizontal_ckf PRIVATE cxx_std_17)
  ament_target_dependencies(test_horizontal_ckf
    rclcpp sensor_msgs geometry_msgs tf2 tf2_eigen tf2_ros
    farol2_interfaces farol2_utils farol2_allocation
  )
  target_link_libraries(test_horizontal_ckf ${GEOGRAPHIC_LIB} Eigen3::Eigen)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
