cmake_minimum_required(VERSION 3.0.2)
project(pointcloud_to_laserscan)

## 使用 C++14 标准
add_compile_options(-std=c++14)

## 查找 catkin 包和系统依赖
find_package(catkin REQUIRED COMPONENTS
  roscpp
  nodelet
  sensor_msgs
  tf2
  tf2_ros
  tf2_sensor_msgs
  laser_geometry
  message_filters
)

## catkin 包配置
catkin_package(
  INCLUDE_DIRS include
  LIBRARIES pointcloud_to_laserscan laserscan_to_pointcloud
  CATKIN_DEPENDS 
    roscpp
    nodelet
    sensor_msgs
    tf2
    tf2_ros
    tf2_sensor_msgs
    laser_geometry
    message_filters
)

###########
## Build ##
###########

## 指定头文件路径
include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

## 构建 pointcloud_to_laserscan nodelet 库
add_library(pointcloud_to_laserscan
  src/pointcloud_to_laserscan_nodelet.cpp
)
add_dependencies(pointcloud_to_laserscan ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(pointcloud_to_laserscan
  ${catkin_LIBRARIES}
)

## 构建 laserscan_to_pointcloud nodelet 库
add_library(laserscan_to_pointcloud
  src/laserscan_to_pointcloud_nodelet.cpp
)
add_dependencies(laserscan_to_pointcloud ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(laserscan_to_pointcloud
  ${catkin_LIBRARIES}
)

## 构建独立节点可执行文件（用于测试或非零拷贝场景）
add_executable(pointcloud_to_laserscan_node
  src/pointcloud_to_laserscan_node.cpp
)
add_dependencies(pointcloud_to_laserscan_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(pointcloud_to_laserscan_node
  pointcloud_to_laserscan
  ${catkin_LIBRARIES}
)

add_executable(laserscan_to_pointcloud_node
  src/laserscan_to_pointcloud_node.cpp
)
add_dependencies(laserscan_to_pointcloud_node ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(laserscan_to_pointcloud_node
  laserscan_to_pointcloud
  ${catkin_LIBRARIES}
)

## 构建测试用的 dummy pointcloud publisher
add_executable(dummy_pointcloud_publisher
  src/dummy_pointcloud_publisher.cpp
)
add_dependencies(dummy_pointcloud_publisher ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(dummy_pointcloud_publisher
  ${catkin_LIBRARIES}
)

#############
## Install ##
#############

## 安装库文件
install(TARGETS 
    pointcloud_to_laserscan
    laserscan_to_pointcloud
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_GLOBAL_BIN_DESTINATION}
)

## 安装可执行文件
install(TARGETS
    pointcloud_to_laserscan_node
    laserscan_to_pointcloud_node
    dummy_pointcloud_publisher
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

## 安装头文件
install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
  FILES_MATCHING PATTERN "*.h" PATTERN "*.hpp"
)

## 安装 launch 文件
install(DIRECTORY launch/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
  FILES_MATCHING PATTERN "*.launch"
)

## 安装 nodelet 插件描述文件
install(FILES nodelets.xml
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
