cmake_minimum_required(VERSION 3.10)
cmake_policy(SET CMP0115 NEW)
project(armor_detection_pkg)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 查找依赖
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(detect_msg REQUIRED)  # 引入 detect_msg 包
find_package(rosidl_default_generators REQUIRED)
find_package(yolovino REQUIRED)



# 假设YoloVino已编译为库并安装到ROS2工作空间，可以用find_package查找
#find_package(YoloVino REQUIRED)
#target_link_libraries(armor_detection_node YoloVino::YoloVino)
include_directories(include)

include_directories(
  include
  ${OpenCV_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIR}
  /home/mikasa/ros2_ws/src/vino_task/src/YoloVino/include
  /opt/ros/jazzy/include
)


# 源文件
set(SOURCES
  "src/armor_detection_node.cpp"
  "src/libraries/network_detector.cpp"
  "src/libraries/kalman_filter_3d.cpp"
  "src/libraries/coordinate_transformer.cpp"
)

# 创建可执行文件
add_executable(armor_detection_node ${SOURCES})


target_include_directories(armor_detection_node PUBLIC ${yolovino_INCLUDE_DIRS})

ament_target_dependencies(armor_detection_node
  rclcpp
  std_msgs
  geometry_msgs
  sensor_msgs
  cv_bridge
  OpenCV
  Eigen3
  detect_msg
  yolovino
)


# 安装目标
install(TARGETS
  armor_detection_node
  DESTINATION lib/${PROJECT_NAME}
)

# 安装启动文件
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

# 安装配置文件
install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)




if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
