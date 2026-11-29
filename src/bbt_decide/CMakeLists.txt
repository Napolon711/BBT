cmake_minimum_required(VERSION 3.16)
project(bbt_decide)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
# 导出 compile_commands.json（build/<pkg>/ 下）：编辑器/clangd 靠它解析头文件路径，
# 没有它 VSCode 里所有 #include 都会标红。多包工作区根的合并版由
# tools/merge_compile_commands.py 生成（colcon build 后跑一次）。
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rm2027_interfaces REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(yaml-cpp REQUIRED)

# 纯逻辑库：区域几何、选点和配置加载，不依赖 ROS。
add_library(bbt_decide_core
  src/geometry.cpp
  src/planner.cpp
  src/config.cpp)
target_include_directories(bbt_decide_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(bbt_decide_core PUBLIC yaml-cpp)

# 行为树节点：直接编排任务选择、导航、机构与失败恢复。
add_library(bbt_decide_bt src/bt.cpp)
target_compile_definitions(bbt_decide_bt PRIVATE
  BBT_TREE_PATH="${CMAKE_CURRENT_SOURCE_DIR}/trees/main.xml"
  BBT_NAV_TREE_PATH="${CMAKE_CURRENT_SOURCE_DIR}/trees/navigation_executor.xml")
target_link_libraries(bbt_decide_bt PUBLIC bbt_decide_core behaviortree_cpp::behaviortree_cpp)

# ROS 适配层：抽象 Ports ↔ 真实话题（本包唯一数据进出口）
add_library(bbt_decide_ros src/ros_ports.cpp)
ament_target_dependencies(bbt_decide_ros rclcpp rclcpp_action std_msgs geometry_msgs nav_msgs nav2_msgs rm2027_interfaces)
target_link_libraries(bbt_decide_ros bbt_decide_core)

# 决策节点
add_executable(bbt_decide_node src/main.cpp)
ament_target_dependencies(bbt_decide_node rclcpp std_msgs ament_index_cpp)
target_link_libraries(bbt_decide_node bbt_decide_core bbt_decide_bt bbt_decide_ros)

# B (NavigationExecutor) owns navigation, tunnel crossing, folding and chassis outputs.
add_executable(navigation_executor_node src/navigation_executor_main.cpp)
ament_target_dependencies(navigation_executor_node rclcpp rclcpp_action std_msgs ament_index_cpp rm2027_interfaces)
target_link_libraries(navigation_executor_node bbt_decide_core bbt_decide_bt bbt_decide_ros)

# A and C are long-lived command executors; the rule tree sends typed intents only.
add_executable(referee_executor_node src/referee_executor_main.cpp)
ament_target_dependencies(referee_executor_node rclcpp std_msgs rm2027_interfaces)
add_executable(aim_executor_node src/aim_executor_main.cpp)
ament_target_dependencies(aim_executor_node rclcpp std_msgs rm2027_interfaces)

install(TARGETS bbt_decide_core bbt_decide_bt bbt_decide_ros
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME})
install(TARGETS bbt_decide_node navigation_executor_node referee_executor_node aim_executor_node
  RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY trees config DESTINATION share/${PROJECT_NAME})
install(FILES launch/bbt.launch.py DESTINATION share/${PROJECT_NAME}/launch)

if(BUILD_TESTING)
  enable_testing()
  # 纯逻辑测试：不需要 ROS 环境，直接跑（走廊洞/换点/多洞/死亡回血全在里面）
  add_executable(bbt_decide_tests test/planner_test.cpp)
  target_link_libraries(bbt_decide_tests bbt_decide_bt)
  add_test(NAME bbt_decide_planner_test COMMAND bbt_decide_tests)

  # 行为树测试：通过生产XML和Ports验证任务、计时、过洞与恢复。
  add_executable(bbt_decide_bt_tests test/bt_test.cpp)
  target_compile_definitions(bbt_decide_bt_tests PRIVATE SRC_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
  target_link_libraries(bbt_decide_bt_tests bbt_decide_bt behaviortree_cpp::behaviortree_cpp)
  add_test(NAME bbt_decide_bt_test COMMAND bbt_decide_bt_tests)

  add_executable(bbt_decide_blackboard_tests test/blackboard_test.cpp)
  target_link_libraries(bbt_decide_blackboard_tests bbt_decide_bt)
  add_test(NAME bbt_decide_blackboard_test COMMAND bbt_decide_blackboard_tests)

  add_executable(bbt_decide_regression_tests test/regression_test.cpp)
  target_compile_definitions(bbt_decide_regression_tests PRIVATE SRC_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
  target_link_libraries(bbt_decide_regression_tests bbt_decide_bt)
  add_test(NAME bbt_decide_regression_test COMMAND bbt_decide_regression_tests)

  add_executable(bbt_decide_geometry_tests test/geometry_test.cpp)
  target_compile_definitions(bbt_decide_geometry_tests PRIVATE SRC_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
  target_link_libraries(bbt_decide_geometry_tests bbt_decide_core)
  add_test(NAME bbt_decide_geometry_test COMMAND bbt_decide_geometry_tests)

  add_executable(bbt_decide_ros_tests test/ros_ports_test.cpp)
  target_link_libraries(bbt_decide_ros_tests bbt_decide_ros)
  add_test(NAME bbt_decide_ros_test COMMAND bbt_decide_ros_tests)
  set_tests_properties(bbt_decide_ros_test PROPERTIES TIMEOUT 30
    ENVIRONMENT "ROS_DOMAIN_ID=197;ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST")
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  add_test(NAME bbt_decide_node_test COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/node_integration_test.py
    $<TARGET_FILE:bbt_decide_node> $<TARGET_FILE:navigation_executor_node>
    $<TARGET_FILE:referee_executor_node> $<TARGET_FILE:aim_executor_node>)
  set_tests_properties(bbt_decide_node_test PROPERTIES TIMEOUT 45)
  add_test(NAME bbt_referee_aim_executor_test COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/executor_integration_test.py
    $<TARGET_FILE:referee_executor_node> $<TARGET_FILE:aim_executor_node>)
  set_tests_properties(bbt_referee_aim_executor_test PROPERTIES TIMEOUT 30)
  add_test(NAME bbt_navigation_executor_shutdown_test COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test/navigation_executor_shutdown_test.py
    $<TARGET_FILE:navigation_executor_node>)
  set_tests_properties(bbt_navigation_executor_shutdown_test PROPERTIES TIMEOUT 15)
  add_test(NAME bbt_arena_adapter_test COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/../../tools/arena/test_support.py)
  add_test(NAME bbt_arena_navigation_test COMMAND ${Python3_EXECUTABLE} -m unittest
    tools.arena.test_bridge tools.test_check_tunnel_suite tools.test_bbt_demo
    tools.test_tunnel_runner tools.test_acceptance_provenance tools.test_analyze_bbt_run
    tools.test_align_map tools.test_bbt_processes)
  set_tests_properties(bbt_arena_navigation_test PROPERTIES
    WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/../.." TIMEOUT 30)
endif()

ament_package()
