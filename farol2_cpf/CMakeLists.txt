cmake_minimum_required(VERSION 3.16)
project(farol2_cpf)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(farol2_planning REQUIRED)
find_package(rosidl_default_generators REQUIRED)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/CpfGamma.msg" "msg/CpfFleet.msg" "srv/SetFleet.srv" DEPENDENCIES std_msgs)
ament_export_dependencies(rosidl_default_runtime)

add_library(cpf_control src/cpf_control.cpp)
target_compile_features(cpf_control PUBLIC cxx_std_17)
target_include_directories(cpf_control PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

add_executable(cpf_node src/cpf_node.cpp)
target_compile_features(cpf_node PUBLIC cxx_std_17)
ament_target_dependencies(cpf_node rclcpp rcl_interfaces std_msgs std_srvs farol2_planning)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} rosidl_typesupport_cpp)
target_link_libraries(cpf_node cpf_control "${cpp_typesupport_target}")

install(TARGETS cpf_control EXPORT export_cpf_control
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS cpf_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch config docs DESTINATION share/${PROJECT_NAME})
install(FILES LICENSE README.md DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/three_medusas_demo DESTINATION lib/${PROJECT_NAME})
ament_export_targets(export_cpf_control HAS_LIBRARY_TARGET)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_cpf_control test/test_cpf_control.cpp)
  target_link_libraries(test_cpf_control cpf_control)
  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_cpf_launch.py TIMEOUT 90
    ARGS "node_executable:=$<TARGET_FILE:cpf_node>")
endif()

ament_package()
