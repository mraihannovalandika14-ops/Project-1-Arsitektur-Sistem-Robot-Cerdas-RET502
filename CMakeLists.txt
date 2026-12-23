cmake_minimum_required(VERSION 3.8)
project(uts_robot_kki)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(OpenCV REQUIRED)

add_executable(autonomous_navigator src/autonomous_navigator.cpp)
target_include_directories(autonomous_navigator PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(autonomous_navigator ${OpenCV_LIBS})
ament_target_dependencies(autonomous_navigator
  rclcpp sensor_msgs nav_msgs geometry_msgs visualization_msgs std_msgs cv_bridge tf2_ros)

install(TARGETS autonomous_navigator DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch urdf worlds rviz DESTINATION share/${PROJECT_NAME})

ament_package()
