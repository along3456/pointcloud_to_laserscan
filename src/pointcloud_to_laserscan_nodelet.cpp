#include "pointcloud_to_laserscan/pointcloud_to_laserscan_nodelet.hpp"

#include <limits>
#include <cmath>
#include <boost/bind.hpp>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <tf2_sensor_msgs/tf2_sensor_msgs.h>
#include <pluginlib/class_list_macros.h>

namespace pointcloud_to_laserscan
{

PointCloudToLaserScanNodelet::PointCloudToLaserScanNodelet()
{
}

PointCloudToLaserScanNodelet::~PointCloudToLaserScanNodelet()
{
}

void PointCloudToLaserScanNodelet::onInit()
{
  // 获取节点句柄
  nh_ = getNodeHandle();
  private_nh_ = getPrivateNodeHandle();

  // 从参数服务器读取参数
  private_nh_.param<std::string>("target_frame", target_frame_, "");
  private_nh_.param<double>("transform_tolerance", tolerance_, 0.01);
  private_nh_.param<double>("min_height", min_height_, std::numeric_limits<double>::min());
  private_nh_.param<double>("max_height", max_height_, std::numeric_limits<double>::max());
  private_nh_.param<double>("angle_min", angle_min_, -M_PI);
  private_nh_.param<double>("angle_max", angle_max_, M_PI);
  private_nh_.param<double>("angle_increment", angle_increment_, M_PI / 180.0);
  private_nh_.param<double>("scan_time", scan_time_, 1.0 / 30.0);
  private_nh_.param<double>("range_min", range_min_, 0.0);
  private_nh_.param<double>("range_max", range_max_, std::numeric_limits<double>::max());
  private_nh_.param<double>("inf_epsilon", inf_epsilon_, 1.0);
  private_nh_.param<bool>("use_inf", use_inf_, true);

  // 获取队列大小参数
  private_nh_.param<int>("queue_size", input_queue_size_, 10);

  // 稀疏点过滤参数
  private_nh_.param<bool>("enable_sparse_filter", enable_sparse_filter_, false);
  private_nh_.param<int>("sparse_filter_window", sparse_filter_window_, 2);
  private_nh_.param<int>("sparse_filter_min_neighbors", sparse_filter_min_neighbors_, 1);
  private_nh_.param<double>("sparse_filter_max_range_diff", sparse_filter_max_range_diff_, 0.5);

  // 参数有效性检查
  if (angle_min_ >= angle_max_)
  {
    NODELET_ERROR("angle_min (%.4f) must be less than angle_max (%.4f)", angle_min_, angle_max_);
    return;
  }
  if (angle_increment_ <= 0.0)
  {
    NODELET_ERROR("angle_increment (%.4f) must be positive", angle_increment_);
    return;
  }
  if (range_min_ < 0.0 || range_max_ <= range_min_)
  {
    NODELET_ERROR("Invalid range settings: range_min=%.2f, range_max=%.2f", range_min_, range_max_);
    return;
  }
  if (max_height_ <= min_height_)
  {
    NODELET_WARN("max_height (%.2f) should be greater than min_height (%.2f)", max_height_, min_height_);
  }

  // 稀疏点过滤参数验证
  if (enable_sparse_filter_)
  {
    if (sparse_filter_window_ < 1)
    {
      NODELET_WARN("sparse_filter_window (%d) should be at least 1, using default value 2", sparse_filter_window_);
      sparse_filter_window_ = 2;
    }
    if (sparse_filter_min_neighbors_ < 1)
    {
      NODELET_WARN("sparse_filter_min_neighbors (%d) should be at least 1, using default value 1", sparse_filter_min_neighbors_);
      sparse_filter_min_neighbors_ = 1;
    }
    if (sparse_filter_max_range_diff_ <= 0.0)
    {
      NODELET_WARN("sparse_filter_max_range_diff (%.2f) should be positive, using default value 0.5", sparse_filter_max_range_diff_);
      sparse_filter_max_range_diff_ = 0.5;
    }
    NODELET_INFO("Sparse filter enabled: window=%d, min_neighbors=%d, max_range_diff=%.2fm", 
                 sparse_filter_window_, sparse_filter_min_neighbors_, sparse_filter_max_range_diff_);
  }

  // 确定是否需要使用 TF 过滤器（只判断一次，提升运行时性能）
  use_tf_filter_ = !target_frame_.empty();
  
  // 如果指定了目标坐标系，提前创建 TF2 组件（只创建一次）
  if (use_tf_filter_)
  {
    tf2_.reset(new tf2_ros::Buffer());
    tf2_listener_.reset(new tf2_ros::TransformListener(*tf2_));
    NODELET_INFO("Using TF2 transform to target frame: %s", target_frame_.c_str());
  }
  else
  {
    NODELET_INFO("No target frame specified, using point cloud frame directly");
  }

  // 创建发布者，使用连接回调实现懒惰订阅
  ros::SubscriberStatusCallback connect_cb = boost::bind(&PointCloudToLaserScanNodelet::connectCb, this);
  pub_ = nh_.advertise<sensor_msgs::LaserScan>("scan", 10, connect_cb, connect_cb);

  NODELET_INFO("PointCloudToLaserScan nodelet initialized");
  NODELET_INFO("Parameters: angle range [%.2f, %.2f], height range [%.2f, %.2f]", 
               angle_min_, angle_max_, min_height_, max_height_);
}

void PointCloudToLaserScanNodelet::connectCb()
{
  // 使用互斥锁保护连接状态
  std::lock_guard<std::mutex> lock(connect_mutex_);

  // 检查是否有订阅者
  if (pub_.getNumSubscribers() > 0)
  {
    // 如果还没有订阅输入话题，则开始订阅
    if (!sub_.getSubscriber())
    {
      NODELET_INFO("Got a subscriber to scan, starting subscriber to cloud_in");

      // 使用预先确定的标志，避免重复判断字符串是否为空
      if (use_tf_filter_)
      {
        // 创建消息过滤器（TF2 组件已在 onInit 中创建）
        message_filter_.reset(new MessageFilter(sub_, *tf2_, target_frame_, input_queue_size_, nh_));
        message_filter_->registerCallback(boost::bind(&PointCloudToLaserScanNodelet::cloudCallback, this, _1));

        // 订阅点云话题
        sub_.subscribe(nh_, "cloud_in", input_queue_size_);
      }
      else
      {
        // 直接订阅，不使用 tf2 过滤
        sub_.subscribe(nh_, "cloud_in", input_queue_size_);
        sub_.registerCallback(boost::bind(&PointCloudToLaserScanNodelet::cloudCallback, this, _1));
      }
    }
  }
  else
  {
    // 如果没有订阅者，取消订阅输入话题并清理 message_filter
    if (sub_.getSubscriber())
    {
      NODELET_INFO("No subscribers to scan, shutting down subscriber to cloud_in");
      sub_.unsubscribe();
      
      // 清理 message_filter
      if (message_filter_)
      {
        message_filter_.reset();
      }
    }
  }
}

void PointCloudToLaserScanNodelet::cloudCallback(const sensor_msgs::PointCloud2ConstPtr& cloud_msg)
{
  // 检查点云是否为空
  if (cloud_msg->width == 0 || cloud_msg->height == 0 || cloud_msg->data.empty())
  {
    NODELET_WARN_THROTTLE(5.0, "Received empty point cloud, skipping");
    return;
  }

  // 创建输出的激光扫描消息
  sensor_msgs::LaserScanPtr scan_msg(new sensor_msgs::LaserScan());
  scan_msg->header = cloud_msg->header;
  
  // 如果使用 TF 过滤器，更新为目标坐标系（初始化时已确定，避免运行时字符串判断）
  if (use_tf_filter_)
  {
    scan_msg->header.frame_id = target_frame_;
  }

  // 设置激光扫描参数
  scan_msg->angle_min = angle_min_;
  scan_msg->angle_max = angle_max_;
  scan_msg->angle_increment = angle_increment_;
  scan_msg->time_increment = 0.0;
  scan_msg->scan_time = scan_time_;
  scan_msg->range_min = range_min_;
  scan_msg->range_max = range_max_;

  // 计算需要创建的激光束数量
  uint32_t ranges_size = std::ceil((scan_msg->angle_max - scan_msg->angle_min) / scan_msg->angle_increment);

  // 初始化距离数组（无障碍物时的值）
  if (use_inf_)
  {
    scan_msg->ranges.assign(ranges_size, std::numeric_limits<double>::infinity());
  }
  else
  {
    scan_msg->ranges.assign(ranges_size, scan_msg->range_max + inf_epsilon_);
  }

  // 坐标变换（使用预先确定的标志，性能优化：避免每次回调都进行字符串比较）
  sensor_msgs::PointCloud2ConstPtr cloud_msg_transformed = cloud_msg;
  if (use_tf_filter_)
  {
    try
    {
      // 执行坐标变换到目标坐标系
      sensor_msgs::PointCloud2Ptr cloud_transformed(new sensor_msgs::PointCloud2());
      tf2_->transform(*cloud_msg, *cloud_transformed, target_frame_, ros::Duration(tolerance_));
      cloud_msg_transformed = cloud_transformed;
    }
    catch (tf2::TransformException& ex)
    {
      NODELET_ERROR_STREAM("Transform failure: " << ex.what());
      return;
    }
  }

  // 遍历点云中的每个点
  for (sensor_msgs::PointCloud2ConstIterator<float> iter_x(*cloud_msg_transformed, "x"),
       iter_y(*cloud_msg_transformed, "y"),
       iter_z(*cloud_msg_transformed, "z");
       iter_x != iter_x.end();
       ++iter_x, ++iter_y, ++iter_z)
  {
    // 过滤 NaN 值
    if (std::isnan(*iter_x) || std::isnan(*iter_y) || std::isnan(*iter_z))
    {
      NODELET_DEBUG("rejected for nan in point(%f, %f, %f)", *iter_x, *iter_y, *iter_z);
      continue;
    }

    // 过滤高度范围
    if (*iter_z > max_height_ || *iter_z < min_height_)
    {
      NODELET_DEBUG("rejected for height %f not in range (%f, %f)", *iter_z, min_height_, max_height_);
      continue;
    }

    // 计算距离（在 XY 平面上的欧氏距离）
    double range = hypot(*iter_x, *iter_y);
    
    // 过滤距离范围
    if (range < range_min_)
    {
      NODELET_DEBUG("rejected for range %f below minimum value %f. Point: (%f, %f, %f)",
                    range, range_min_, *iter_x, *iter_y, *iter_z);
      continue;
    }
    if (range > range_max_)
    {
      NODELET_DEBUG("rejected for range %f above maximum value %f. Point: (%f, %f, %f)",
                    range, range_max_, *iter_x, *iter_y, *iter_z);
      continue;
    }

    // 计算角度
    double angle = atan2(*iter_y, *iter_x);
    
    // 过滤角度范围
    if (angle < scan_msg->angle_min || angle > scan_msg->angle_max)
    {
      NODELET_DEBUG("rejected for angle %f not in range (%f, %f)", angle, scan_msg->angle_min, scan_msg->angle_max);
      continue;
    }

    // 计算对应的激光束索引
    int index = (angle - scan_msg->angle_min) / scan_msg->angle_increment;
    
    // 边界检查：防止浮点数误差导致越界
    if (index >= 0 && index < static_cast<int>(scan_msg->ranges.size()))
    {
      // 如果新的距离更小，则更新（保留最近的障碍物）
      if (range < scan_msg->ranges[index])
      {
        scan_msg->ranges[index] = range;
      }
    }
    else
    {
      NODELET_DEBUG("Index out of bounds: %d (size: %zu), angle: %f", 
                    index, scan_msg->ranges.size(), angle);
    }
  }

  // 稀疏点过滤：移除孤立的噪声点
  if (enable_sparse_filter_)
  {
    // 计算无效值（用于判断是否为有效点）
    double invalid_value = use_inf_ ? std::numeric_limits<double>::infinity() 
                                     : (scan_msg->range_max + inf_epsilon_);
    
    // 创建一个临时数组存储过滤结果
    std::vector<float> filtered_ranges = scan_msg->ranges;
    int filtered_count = 0;
    
    // 遍历每个激光束
    for (size_t i = 0; i < scan_msg->ranges.size(); ++i)
    {
      // 如果当前点无效，跳过
      if (std::isinf(scan_msg->ranges[i]) || scan_msg->ranges[i] >= invalid_value)
      {
        continue;
      }
      
      // 检查邻居
      int valid_neighbors = 0;
      double center_range = scan_msg->ranges[i];
      
      // 检查左右各 sparse_filter_window_ 个邻居
      for (int offset = -sparse_filter_window_; offset <= sparse_filter_window_; ++offset)
      {
        if (offset == 0) continue;  // 跳过中心点本身
        
        int neighbor_idx = static_cast<int>(i) + offset;
        
        // 边界检查
        if (neighbor_idx < 0 || neighbor_idx >= static_cast<int>(scan_msg->ranges.size()))
        {
          continue;
        }
        
        double neighbor_range = scan_msg->ranges[neighbor_idx];
        
        // 如果邻居有效且距离差在阈值内，计为有效邻居
        if (!std::isinf(neighbor_range) && neighbor_range < invalid_value)
        {
          double range_diff = std::abs(neighbor_range - center_range);
          if (range_diff <= sparse_filter_max_range_diff_)
          {
            valid_neighbors++;
          }
        }
      }
      
      // 如果有效邻居数量不足，将该点标记为无效（孤立噪声点）
      if (valid_neighbors < sparse_filter_min_neighbors_)
      {
        filtered_ranges[i] = invalid_value;
        filtered_count++;
        NODELET_DEBUG("Filtered sparse point at index %zu (range=%.2f, valid_neighbors=%d)", 
                      i, center_range, valid_neighbors);
      }
    }
    
    // 应用过滤结果
    scan_msg->ranges = filtered_ranges;
    
    // 输出统计信息（限流，避免刷屏）
    if (filtered_count > 0)
    {
      NODELET_DEBUG_THROTTLE(1.0, "Sparse filter removed %d isolated points", filtered_count);
    }
  }

  // 发布激光扫描消息
  pub_.publish(scan_msg);
}

}  // namespace pointcloud_to_laserscan

// 导出 nodelet 插件
PLUGINLIB_EXPORT_CLASS(pointcloud_to_laserscan::PointCloudToLaserScanNodelet, nodelet::Nodelet)

