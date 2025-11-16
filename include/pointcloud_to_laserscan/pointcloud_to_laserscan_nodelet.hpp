#ifndef POINTCLOUD_TO_LASERSCAN__POINTCLOUD_TO_LASERSCAN_NODELET_HPP_
#define POINTCLOUD_TO_LASERSCAN__POINTCLOUD_TO_LASERSCAN_NODELET_HPP_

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

namespace pointcloud_to_laserscan
{

typedef tf2_ros::MessageFilter<sensor_msgs::PointCloud2> MessageFilter;

/**
 * @class PointCloudToLaserScanNodelet
 * @brief Nodelet 类，用于将输入的点云数据转换为激光扫描数据
 * 
 * 该类继承自 nodelet::Nodelet，实现了将 3D 点云投影到 2D 激光扫描平面的功能。
 * 使用 nodelet 框架可以实现零拷贝数据传输，显著提升性能。
 * 
 * 原始代码来自 turtlebot 的 pointcloud_to_laserscan 实现。
 */
class PointCloudToLaserScanNodelet : public nodelet::Nodelet
{
public:
  /**
   * @brief 构造函数
   */
  PointCloudToLaserScanNodelet();

  /**
   * @brief 析构函数
   */
  virtual ~PointCloudToLaserScanNodelet();

private:
  /**
   * @brief Nodelet 初始化函数
   * 
   * 在 nodelet 被加载时调用，用于初始化参数、发布者和订阅者
   */
  virtual void onInit();

  /**
   * @brief 点云数据回调函数
   * @param cloud_msg 输入的点云消息（使用 ConstPtr 实现零拷贝）
   * 
   * 该函数将点云数据投影到 2D 平面并转换为激光扫描数据
   */
  void cloudCallback(const sensor_msgs::PointCloud2ConstPtr& cloud_msg);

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
  message_filters::Subscriber<sensor_msgs::PointCloud2> sub_;  ///< 点云订阅者
  ros::Publisher pub_;                                          ///< 激光扫描发布者

  // 连接管理
  std::mutex connect_mutex_;  ///< 保护订阅连接的互斥锁

  // ROS 参数
  int input_queue_size_;      ///< 输入队列大小
  std::string target_frame_;  ///< 目标坐标系
  double tolerance_;          ///< 坐标变换时间容差
  bool use_tf_filter_;        ///< 是否使用 TF 消息过滤器（初始化时确定，避免运行时判断）

  // 扫描参数
  double min_height_;        ///< 点云高度过滤最小值（米）
  double max_height_;        ///< 点云高度过滤最大值（米）
  double angle_min_;         ///< 扫描角度最小值（弧度）
  double angle_max_;         ///< 扫描角度最大值（弧度）
  double angle_increment_;   ///< 扫描角度增量（弧度）
  double scan_time_;         ///< 扫描时间（秒）
  double range_min_;         ///< 测距最小值（米）
  double range_max_;         ///< 测距最大值（米）
  bool use_inf_;             ///< 是否使用无穷大表示无障碍物
  double inf_epsilon_;       ///< 无障碍物时的距离增量

  // 稀疏点过滤参数
  bool enable_sparse_filter_;      ///< 是否启用稀疏点过滤（过滤孤立噪声点）
  int sparse_filter_window_;       ///< 稀疏点检测窗口大小（检查左右各N个邻居）
  int sparse_filter_min_neighbors_; ///< 最小有效邻居数（窗口内至少需要的有效点数）
  double sparse_filter_max_range_diff_; ///< 最大距离差异（米，邻居距离差异超过此值视为无效邻居）
};

}  // namespace pointcloud_to_laserscan

#endif  // POINTCLOUD_TO_LASERSCAN__POINTCLOUD_TO_LASERSCAN_NODELET_HPP_

