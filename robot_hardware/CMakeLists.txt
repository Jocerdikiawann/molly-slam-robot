cmake_minimum_required(VERSION 3.8)
project(robot_hardware)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

include_directories(include)

add_executable(esp32_bridge_node
    src/esp32_bridge_node.cpp
    src/serial_transport.cpp
    src/odometry.cpp
)

ament_target_dependencies(esp32_bridge_node
    rclcpp
    geometry_msgs
    nav_msgs
    sensor_msgs
    tf2_ros
)

install(
    TARGETS esp32_bridge_node
    DESTINATION lib/${PROJECT_NAME}
)

install(
    DIRECTORY include/
    DESTINATION include/
)

install(
    DIRECTORY config/
    DESTINATION share/${PROJECT_NAME}/config
)

ament_package()
