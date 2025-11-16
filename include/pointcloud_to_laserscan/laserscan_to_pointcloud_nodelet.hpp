#ifndef POINTCLOUD_TO_LASERSCAN__LASERSCAN_TO_POINTCLOUD_NODELET_HPP_
#define POINTCLOUD_TO_LASERSCAN__LASERSCAN_TO_POINTCLOUD_NODELET_HPP_

#include <memory>
#include <string>
#include <mutex>

#include <ros/ros.h>
#include <nodelet/nodelet.h>
#include <sensor_msgs/LaserScan.h>
#include <sensor_msgs/PointCloud2.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/message_filter.h>
#include <message_filters/subscriber.h>
#include <laser_geometry/laser_geometry.h>

namespace pointcloud_to_laserscan
{

typedef tf2_ros::MessageFilter<sensor_msgs::LaserScan> MessageFilter;

/**
 * @class LaserScanToPointCloudNodelet
 * @brief Nodelet 类，用于将输入的激光扫描数据转换为点云数据
 * 
 * 该类继承自 nodelet::Nodelet，实现了将 2D 激光扫描转换为 3D 点云的功能。
 * 使用 nodelet 框架可以实现零拷贝数据传输，显著提升性能。
 * 这在可视化或需要统一传感器数据格式时很有用。
 */
class LaserScanToPointCloudNodelet : public nodelet::Nodelet
{
public:
  /**
   * @brief 构造函数
   */
  LaserScanToPointCloudNodelet();

  /**
   * @brief 析构函数
   */
  virtual ~LaserScanToPointCloudNodelet();

private:
  /**
   * @brief Nodelet 初始化函数
   * 
   * 在 nodelet 被加载时调用，用于初始化参数、发布者和订阅者
   */
  virtual void onInit();

  /**
   * @brief 激光扫描数据回调函数
   * @param scan_msg 输入的激光扫描消息（使用 ConstPtr 实现零拷贝）
   * 
   * 该函数将激光扫描数据投影到 3D 空间并转换为点云数据
   */
  void scanCallback(const sensor_msgs::LaserScanConstPtr& scan_msg);

  /**
   * @brief 连接回调函数
   * 
   * 当有订阅者订阅或取消订阅输出话题时调用
   * 实现了懒惰订阅机制：只有在有订阅者时才订阅输入话题
   */
  void connectCb();

  // ROS NodeHandle（节点句柄）
  ros::NodeHandle nh_;          ///< 公共命名空间的节点句柄
  ros::NodeHandle private_nh_;  ///< 私有命名空间的节点句柄

  // TF2 坐标变换相关
  std::shared_ptr<tf2_ros::Buffer> tf2_;                      ///< TF2 缓冲区
  std::shared_ptr<tf2_ros::TransformListener> tf2_listener_;  ///< TF2 监听器
  std::shared_ptr<MessageFilter> message_filter_;             ///< 消息过滤器（用于同步坐标变换）

  // ROS 通信接口
  message_filters::Subscriber<sensor_msgs::LaserScan> sub_;  ///< 激光扫描订阅者
  ros::Publisher pub_;                                        ///< 点云发布者

  // 连接管理
  std::mutex connect_mutex_;  ///< 保护订阅连接的互斥锁

  // 激光投影工具
  laser_geometry::LaserProjection projector_;  ///< 激光几何投影器

  // ROS 参数
  int input_queue_size_;      ///< 输入队列大小
  std::string target_frame_;  ///< 目标坐标系
  double tolerance_;          ///< 坐标变换时间容差
  bool use_tf_filter_;        ///< 是否使用 TF 消息过滤器（初始化时确定，避免运行时判断）
};

}  // namespace pointcloud_to_laserscan

#endif  // POINTCLOUD_TO_LASERSCAN__LASERSCAN_TO_POINTCLOUD_NODELET_HPP_

