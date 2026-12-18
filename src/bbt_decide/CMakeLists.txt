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

# 地图库：加载 maps.yaml、选表、加载检查。只管数据，不依赖 ROS。
add_library(bbt_map src/map_config.cpp)
target_include_directories(bbt_map PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(bbt_map PUBLIC yaml-cpp)

# 新版决策 D 核心：纯 C++ 规则 + BehaviorTree.CPP，不依赖 ROS。
add_library(bbt_decision src/decision_engine.cpp)
target_compile_definitions(bbt_decision PRIVATE
  BBT_DECISION_TREE_PATH="${CMAKE_CURRENT_SOURCE_DIR}/trees/decision.xml")
target_include_directories(bbt_decision PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(bbt_decision PUBLIC bbt_map behaviortree_cpp::behaviortree_cpp yaml-cpp)

# 新版导航执行器 B 核心：纯 C++ 路由与执行树，不依赖 ROS。
add_library(bbt_navigation src/navigation_engine.cpp)
target_compile_definitions(bbt_navigation PRIVATE
  BBT_NAVIGATION_TREE_PATH="${CMAKE_CURRENT_SOURCE_DIR}/trees/navigation.xml")
target_include_directories(bbt_navigation PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(bbt_navigation PUBLIC bbt_map behaviortree_cpp::behaviortree_cpp)

# 决策节点 D：接 RefereeClient、AimClient 与 B 导航 Action。
add_executable(bbt_decide_node
  src/main.cpp
  src/referee_client.cpp
  src/aim_client.cpp)
ament_target_dependencies(bbt_decide_node
  rclcpp rclcpp_action std_msgs nav_msgs rm2027_interfaces ament_index_cpp)
target_link_libraries(bbt_decide_node bbt_decision)

# 导航执行器节点 B：独立常驻节点，持有执行树与物理通行状态。
add_executable(navigation_executor_node src/navigation_executor_main.cpp)
ament_target_dependencies(navigation_executor_node
  rclcpp rclcpp_action std_msgs geometry_msgs nav_msgs nav2_msgs ament_index_cpp rm2027_interfaces)
target_link_libraries(navigation_executor_node bbt_navigation)

# 裁判执行器节点 A：3 槽 FIFO、30 Hz /ref_tx、1.1 s 结果窗口与红蓝坐标转换。
add_executable(referee_executor_node
  src/referee_executor.cpp
  src/referee_state.cpp
  src/referee_executor_main.cpp)
target_include_directories(referee_executor_node PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
ament_target_dependencies(referee_executor_node rclcpp rm2027_interfaces)

# 自瞄执行器节点 C：20 ms 重发 AimCommand 直到匹配回执。
add_executable(aim_executor_node
  src/aim_executor.cpp
  src/aim_bt_nodes.cpp
  src/aim_executor_main.cpp)
target_include_directories(aim_executor_node PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
ament_target_dependencies(aim_executor_node rclcpp rm2027_interfaces ament_index_cpp)
target_link_libraries(aim_executor_node behaviortree_cpp::behaviortree_cpp)

install(TARGETS bbt_map bbt_decision bbt_navigation
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME})
install(TARGETS bbt_decide_node navigation_executor_node referee_executor_node aim_executor_node
  RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY trees config DESTINATION share/${PROJECT_NAME})
install(FILES launch/bbt.launch.py DESTINATION share/${PROJECT_NAME}/launch)

ament_package()
