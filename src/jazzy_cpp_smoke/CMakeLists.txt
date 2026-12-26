cmake_minimum_required(VERSION 3.8)
project(jazzy_cpp_smoke)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies  —— 所有依赖统一在这里 find，且必须在 ament_target_dependencies 之前
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(nav2_msgs REQUIRED)

add_executable(hello_node src/hello_node.cpp)
add_executable(robot_publisher src/robot_publisher.cpp)
add_executable(robot_node src/robot_node.cpp)
add_executable(patrol_node src/patrol_node.cpp)

target_include_directories(hello_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_compile_features(hello_node PUBLIC cxx_std_17)
target_compile_features(robot_publisher PUBLIC cxx_std_17)
target_compile_features(robot_node PUBLIC cxx_std_17)
target_compile_features(patrol_node PUBLIC cxx_std_17)

ament_target_dependencies(
  hello_node
  "rclcpp"
)

ament_target_dependencies(
  robot_publisher
  "rclcpp"
  "std_msgs"
)

# robot_node 订阅 /scan（sensor_msgs）并发布 /cmd_vel（geometry_msgs）
ament_target_dependencies(
  robot_node
  "rclcpp"
  "geometry_msgs"
  "sensor_msgs"
)

ament_target_dependencies(
  patrol_node
  "rclcpp"
  "rclcpp_action"
  "nav2_msgs"
)

install(TARGETS
  hello_node
  robot_publisher
  robot_node
  patrol_node
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
  PATTERN "*.pyc" EXCLUDE
)
install(DIRECTORY
  maps
  urdf
  rviz
  meshes
  worlds
  config
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # 这里不要再 find_package(geometry_msgs)，已经在顶部找过了
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
