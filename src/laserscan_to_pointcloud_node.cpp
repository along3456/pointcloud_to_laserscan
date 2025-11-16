/**
 * @file laserscan_to_pointcloud_node.cpp
 * @brief 独立节点包装器，用于将 LaserScanToPointCloudNodelet 作为独立进程运行
 * 
 * 该文件提供了一个简单的 main 函数，将 nodelet 作为独立节点运行。
 * 这在不需要零拷贝优化或调试时很有用。
 * 
 * 使用方法:
 *   rosrun pointcloud_to_laserscan laserscan_to_pointcloud_node
 */

#include <ros/ros.h>
#include <nodelet/loader.h>

/**
 * @brief 主函数
 * @param argc 命令行参数数量
 * @param argv 命令行参数数组
 * @return 退出状态码
 */
int main(int argc, char** argv)
{
  // 初始化 ROS 节点
  ros::init(argc, argv, "laserscan_to_pointcloud");

  // 创建 nodelet 加载器
  nodelet::Loader nodelet_loader;

  // 加载 nodelet（作为独立节点运行）
  nodelet::M_string remap(ros::names::getRemappings());
  nodelet::V_string nargv;
  std::string nodelet_name = ros::this_node::getName();
  
  // 加载 LaserScanToPointCloudNodelet
  nodelet_loader.load(nodelet_name, "pointcloud_to_laserscan/LaserScanToPointCloudNodelet",
                      remap, nargv);

  // 等待关闭信号
  ros::spin();

  return 0;
}
