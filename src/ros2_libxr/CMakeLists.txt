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

if(BUILD_TESTING)
  enable_testing()
  add_executable(shared_topic_test test/shared_topic_test.cpp)
  target_link_libraries(shared_topic_test shared_topic)
  add_test(NAME shared_topic_test COMMAND shared_topic_test)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  add_test(NAME bridge_integration_test COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/bridge_integration_test.py $<TARGET_FILE:ros2_libxr_node>)
  set_tests_properties(bridge_integration_test PROPERTIES TIMEOUT 20
    ENVIRONMENT "ROS_DOMAIN_ID=191;ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST")
  add_test(NAME autoaim_bridge_test COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/autoaim_bridge_test.py $<TARGET_FILE:autoaim_bridge_node>)
  set_tests_properties(autoaim_bridge_test PROPERTIES TIMEOUT 20
    ENVIRONMENT "ROS_DOMAIN_ID=192;ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST")
endif()

ament_package()
