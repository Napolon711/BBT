cmake_minimum_required(VERSION 3.8)
project(ros2_libxr)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rm2027_interfaces REQUIRED)

add_library(shared_topic STATIC
  src/shared_topic.cpp
)
target_include_directories(shared_topic PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_compile_options(shared_topic PRIVATE -Wall -Wextra)

add_executable(ros2_libxr_node src/bridge_node.cpp)
target_compile_options(ros2_libxr_node PRIVATE -Wall -Wextra)
target_link_libraries(ros2_libxr_node shared_topic)

ament_target_dependencies(ros2_libxr_node
  rclcpp
  std_msgs
  rm2027_interfaces
)

add_executable(autoaim_bridge_node src/autoaim_bridge_node.cpp)
target_compile_options(autoaim_bridge_node PRIVATE -Wall -Wextra)
target_link_libraries(autoaim_bridge_node shared_topic)

ament_target_dependencies(autoaim_bridge_node
  rclcpp
  std_msgs
  rm2027_interfaces
)

install(TARGETS ros2_libxr_node autoaim_bridge_node
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
