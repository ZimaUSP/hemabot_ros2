cmake_minimum_required(VERSION 3.8)
project(hema_hardware)

find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(hema_bicycle_backend REQUIRED)
find_package(hema_drive_core REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/differential_drive_hardware.cpp
  src/fake_bicycle_io.cpp
  src/linux_raspberry_platform.cpp
  src/raspberry_bicycle_io.cpp)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_compile_options(${PROJECT_NAME} PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(${PROJECT_NAME}
  hardware_interface
  hema_bicycle_backend
  hema_drive_core
  pluginlib
  rclcpp
  rclcpp_lifecycle)

pluginlib_export_plugin_description_file(hardware_interface hema_hardware.xml)

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config docs DESTINATION share/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})
install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_differential_drive_hardware
    test/test_differential_drive_hardware.cpp)
  target_link_libraries(test_differential_drive_hardware ${PROJECT_NAME})
  ament_target_dependencies(test_differential_drive_hardware
    hardware_interface pluginlib rclcpp rclcpp_lifecycle)
endif()

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(
  hardware_interface hema_bicycle_backend hema_drive_core pluginlib rclcpp rclcpp_lifecycle)
ament_package()
