cmake_minimum_required(VERSION 3.8)
project(firmware_minihema)

# Find required packages
find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(std_srvs REQUIRED)

# Include directories
include_directories(include)

# ------------------------------------------------------------------------------
# minihema_hardware library
# ------------------------------------------------------------------------------

add_library(minihema_hardware SHARED 
  src/minihema_hardware.cpp 
  src/wheel.cpp 
  src/KeyesDriver.c
  src/motor_encoder.c
  src/wheel_speed_controller.cpp
)

target_include_directories(minihema_hardware PRIVATE include)

ament_target_dependencies(
  minihema_hardware
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
)

target_link_libraries(minihema_hardware wiringPi pthread)

pluginlib_export_plugin_description_file(hardware_interface minihema_hardware.xml)

# Install library and headers
install(
  DIRECTORY include/
  DESTINATION include/minihema_hardware
)

install(
  TARGETS minihema_hardware
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
)

# ------------------------------------------------------------------------------
# motor_test executable
# ------------------------------------------------------------------------------

add_executable(motor_test
  src/motor_test.cpp 
  src/motor_encoder.c
  src/KeyesDriver.c
)

ament_target_dependencies(motor_test
  rclcpp
  std_srvs
)

target_link_libraries(motor_test
  m
  wiringPi
  pthread
  crypt
  rt
)

target_compile_options(motor_test PRIVATE -w)  # Remove warnings (optional)
target_compile_features(motor_test PRIVATE cxx_std_11)

# ------------------------------------------------------------------------------
# Install executables
# ------------------------------------------------------------------------------

install(
  TARGETS 
    motor_test
  DESTINATION lib/${PROJECT_NAME}
)
# ------------------------------------------------------------------------------
# motor_stop executable
# ------------------------------------------------------------------------------

add_executable(motor_stop
  src/motor_stop.c
  src/motor_encoder.c
  src/KeyesDriver.c
)

ament_target_dependencies(motor_stop
  rclcpp
  std_srvs
)

target_link_libraries(motor_stop
  m
  wiringPi
  pthread
  crypt
  rt
)

target_compile_options(motor_stop PRIVATE -w)  # Remove warnings (optional)

# ------------------------------------------------------------------------------
# Install executables
# ------------------------------------------------------------------------------

install(
  TARGETS
    motor_stop
  DESTINATION lib/${PROJECT_NAME}
)


# ------------------------------------------------------------------------------
# test_encoder executable
# ------------------------------------------------------------------------------

add_executable(test_encoder
  src/test_encoder.c
  src/motor_encoder.c
  src/KeyesDriver.c
)

ament_target_dependencies(test_encoder
  rclcpp
  std_srvs
)

target_link_libraries(test_encoder
  m
  wiringPi
  pthread
  crypt
  rt
)

target_compile_options(test_encoder PRIVATE -w)  # Remove warnings (optional)

# ------------------------------------------------------------------------------
# Install executables
# ------------------------------------------------------------------------------

install(
  TARGETS
    test_encoder
  DESTINATION lib/${PROJECT_NAME}
)

add_executable(test_encoders
  src/test_encoder.c
  src/motor_encoder.c
  src/KeyesDriver.c
)

ament_target_dependencies(test_encoders
  rclcpp
  std_srvs
)

target_link_libraries(test_encoders
  m
  wiringPi
  pthread
  crypt
  rt
)

target_compile_options(test_encoders PRIVATE -w)

install(
  TARGETS
    test_encoders
  DESTINATION lib/${PROJECT_NAME}
)


# ------------------------------------------------------------------------------
# Diagnostic scripts
# ------------------------------------------------------------------------------

install(
  PROGRAMS
    scripts/measure_drive_latency.py
    scripts/calibrate_wheel_speed.py
  DESTINATION lib/${PROJECT_NAME}
)

# ------------------------------------------------------------------------------
# Tests (pure C++, no ROS or wiringPi needed)
# ------------------------------------------------------------------------------

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_wheel_speed_controller
    test/test_wheel_speed_controller.cpp
    src/wheel_speed_controller.cpp
    src/wheel.cpp
  )
  target_include_directories(test_wheel_speed_controller PRIVATE include)
endif()

# ------------------------------------------------------------------------------
# Export the library
# ------------------------------------------------------------------------------

ament_export_libraries(minihema_hardware)

ament_package()

