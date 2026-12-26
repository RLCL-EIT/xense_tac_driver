cmake_minimum_required(VERSION 3.16)
project(xense_tac_driver LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(XenseSDK 0.2.0 EXACT CONFIG REQUIRED)

add_executable(replay_node src/replay_node.cpp)
target_compile_features(replay_node PRIVATE cxx_std_17)
target_compile_options(replay_node PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(replay_node rclcpp geometry_msgs sensor_msgs)
target_link_libraries(replay_node XenseSDK::xensesdk)
set_target_properties(replay_node PROPERTIES INSTALL_RPATH_USE_LINK_PATH TRUE)

install(TARGETS replay_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
ament_package()
