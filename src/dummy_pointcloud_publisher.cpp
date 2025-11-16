/**
 * @file dummy_pointcloud_publisher.cpp
 * @brief 测试用的虚拟点云发布器
 * 
 * 该程序生成随机点云数据用于测试 pointcloud_to_laserscan 功能。
 * 点云数据在指定的空间范围内随机分布。
 */

#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <random>

/**
 * @brief 主函数
 * @param argc 命令行参数数量
 * @param argv 命令行参数数组
 * @return 退出状态码
 * 
 * 该程序接受以下参数：
 * - cloud_frame_id: 点云的坐标系 ID（默认: "cloud"）
 * - cloud_extent: 点云范围（米，默认: 10.0）
 * - cloud_size: 点云中点的数量（默认: 100）
 * - cloud_seed: 随机数生成器种子（默认: 0）
 */
int main(int argc, char** argv)
{
  // 初始化 ROS 节点
  ros::init(argc, argv, "dummy_pointcloud_publisher");
  ros::NodeHandle nh;
  ros::NodeHandle private_nh("~");

  // 创建点云发布者
  ros::Publisher pub = nh.advertise<sensor_msgs::PointCloud2>("cloud", 10);

  // 获取参数
  std::string frame_id;
  double extent;
  int size, seed;
  private_nh.param<std::string>("cloud_frame_id", frame_id, "cloud");
  private_nh.param<double>("cloud_extent", extent, 10.0);
  private_nh.param<int>("cloud_size", size, 100);
  private_nh.param<int>("cloud_seed", seed, 0);

  ROS_INFO("Dummy PointCloud2 Publisher started");
  ROS_INFO("  frame_id: %s", frame_id.c_str());
  ROS_INFO("  extent: %.2f m", extent);
  ROS_INFO("  size: %d points", size);
  ROS_INFO("  seed: %d", seed);

  // 创建点云消息
  sensor_msgs::PointCloud2 dummy_cloud;
  sensor_msgs::PointCloud2Modifier modifier(dummy_cloud);
  
  // 设置点云字段：x, y, z
  modifier.setPointCloud2Fields(3,
    "x", 1, sensor_msgs::PointField::FLOAT32,
    "y", 1, sensor_msgs::PointField::FLOAT32,
    "z", 1, sensor_msgs::PointField::FLOAT32);
  
  // 调整点云大小
  modifier.resize(size);

  // 初始化随机数生成器
  std::mt19937 gen(seed);
  std::uniform_real_distribution<float> distribution(-extent / 2.0, extent / 2.0);

  // 生成随机点
  sensor_msgs::PointCloud2Iterator<float> iter_x(dummy_cloud, "x");
  sensor_msgs::PointCloud2Iterator<float> iter_y(dummy_cloud, "y");
  sensor_msgs::PointCloud2Iterator<float> iter_z(dummy_cloud, "z");
  
  for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z)
  {
    *iter_x = distribution(gen);
    *iter_y = distribution(gen);
    *iter_z = distribution(gen);
  }

  // 设置坐标系
  dummy_cloud.header.frame_id = frame_id;

  // 以 1 Hz 频率发布点云
  ros::Rate rate(1.0);
  while (ros::ok())
  {
    // 更新时间戳
    dummy_cloud.header.stamp = ros::Time::now();
    
    // 发布点云
    pub.publish(dummy_cloud);
    
    ROS_DEBUG("Published dummy point cloud with %d points", size);
    
    // 处理回调并休眠
    ros::spinOnce();
    rate.sleep();
  }

  return 0;
}
