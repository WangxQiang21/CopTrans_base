cmake_minimum_required(VERSION 3.8)
project(fwis_common)

find_package(ament_cmake REQUIRED)
find_package(nav_msgs REQUIRED)
add_library(fwis_sccc STATIC src/sccc.cpp)
target_compile_features(fwis_sccc PUBLIC cxx_std_17)
target_compile_options(fwis_sccc PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(fwis_sccc PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
set_target_properties(fwis_sccc PROPERTIES POSITION_INDEPENDENT_CODE ON)
install(TARGETS fwis_sccc EXPORT fwis_sccc_targets DESTINATION lib)
ament_export_targets(fwis_sccc_targets HAS_LIBRARY_TARGET)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
ament_export_include_directories(include)
ament_export_dependencies(nav_msgs)

ament_package()
