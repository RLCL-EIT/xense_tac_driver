cmake_minimum_required(VERSION 3.16)
project(xense_tac_driver VERSION 0.1.0 LANGUAGES CXX)
include(GNUInstallDirs)
find_package(XenseSDK 0.2.0 EXACT CONFIG REQUIRED)
# SDK 0.2.0 has no ELF SONAME. Avoid embedding its build-time path in DT_NEEDED.
set_property(TARGET XenseSDK::xensesdk PROPERTY IMPORTED_NO_SONAME TRUE)

add_library(xense_tac_driver SHARED src/client.cpp)
add_library(xense_tac_driver::driver ALIAS xense_tac_driver)
target_compile_features(xense_tac_driver PUBLIC cxx_std_17)
target_compile_options(xense_tac_driver PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(xense_tac_driver PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(xense_tac_driver PRIVATE XenseSDK::xensesdk)
set_target_properties(xense_tac_driver PROPERTIES
  VERSION ${PROJECT_VERSION} SOVERSION 0 EXPORT_NAME driver INSTALL_RPATH_USE_LINK_PATH TRUE)
install(TARGETS xense_tac_driver EXPORT export_driver LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR})
install(DIRECTORY include/ DESTINATION include)

option(XENSE_BUILD_ROS_PUBLISHER "Build ROS 2 publisher and replay" ON)
if(XENSE_BUILD_ROS_PUBLISHER)
  find_package(ament_cmake REQUIRED)
  find_package(rclcpp REQUIRED)
  find_package(geometry_msgs REQUIRED)
  find_package(sensor_msgs REQUIRED)
  find_package(std_msgs REQUIRED)
  add_executable(xense_tac_publisher src/publisher.cpp)
  add_executable(replay_node src/replay_node.cpp)
  target_link_libraries(replay_node PRIVATE XenseSDK::xensesdk)
  foreach(node IN ITEMS xense_tac_publisher replay_node)
    target_compile_options(${node} PRIVATE -Wall -Wextra -Wpedantic)
    target_link_libraries(${node} PRIVATE xense_tac_driver)
    ament_target_dependencies(${node} PUBLIC rclcpp geometry_msgs sensor_msgs std_msgs)
    set_target_properties(${node} PROPERTIES INSTALL_RPATH "$ORIGIN/.." INSTALL_RPATH_USE_LINK_PATH TRUE)
    install(TARGETS ${node} DESTINATION lib/${PROJECT_NAME})
  endforeach()
  install(DIRECTORY launch meshes urdf rviz DESTINATION share/${PROJECT_NAME} PATTERN "__pycache__" EXCLUDE)
  ament_export_targets(export_driver HAS_LIBRARY_TARGET)
  ament_package()
else()
  include(CMakePackageConfigHelpers)
  set(config_dir share/${PROJECT_NAME}/cmake)
  install(EXPORT export_driver NAMESPACE xense_tac_driver:: DESTINATION ${config_dir})
  configure_package_config_file(cmake/xense_tac_driverConfig.cmake.in
    ${CMAKE_CURRENT_BINARY_DIR}/xense_tac_driverConfig.cmake INSTALL_DESTINATION ${config_dir})
  write_basic_package_version_file(
    ${CMAKE_CURRENT_BINARY_DIR}/xense_tac_driverConfigVersion.cmake
    VERSION ${PROJECT_VERSION} COMPATIBILITY SameMajorVersion)
  install(FILES ${CMAKE_CURRENT_BINARY_DIR}/xense_tac_driverConfig.cmake
    ${CMAKE_CURRENT_BINARY_DIR}/xense_tac_driverConfigVersion.cmake DESTINATION ${config_dir})
endif()
