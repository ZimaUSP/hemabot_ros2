cmake_minimum_required(VERSION 3.8)
project(hema_bicycle_backend)

find_package(ament_cmake REQUIRED)
find_package(hema_drive_core REQUIRED)

add_library(${PROJECT_NAME} SHARED src/bicycle_backend.cpp)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_compile_options(${PROJECT_NAME} PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(${PROJECT_NAME} hema_drive_core)

install(DIRECTORY include/ DESTINATION include)
install(FILES README.md DESTINATION share/${PROJECT_NAME})
install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_bicycle_backend test/test_bicycle_backend.cpp)
  target_link_libraries(test_bicycle_backend ${PROJECT_NAME})
  ament_target_dependencies(test_bicycle_backend hema_drive_core)
endif()

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(hema_drive_core)
ament_package()
