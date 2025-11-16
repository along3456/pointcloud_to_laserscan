#include "pointcloud_to_laserscan/laserscan_to_pointcloud_nodelet.hpp"

#include <boost/bind.hpp>
#include <tf2_sensor_msgs/tf2_sensor_msgs.h>
#include <pluginlib/class_list_macros.h>

namespace pointcloud_to_laserscan
{

LaserScanToPointCloudNodelet::LaserScanToPointCloudNodelet()
{
}

LaserScanToPointCloudNodelet::~LaserScanToPointCloudNodelet()
{
}

void LaserScanToPointCloudNodelet::onInit()
{
  // 获取节点句柄
  nh_ = getNodeHandle();
  private_nh_ = getPrivateNodeHandle();

  // 从参数服务器读取参数
  private_nh_.param<std::string>("target_frame", target_frame_, "");
  private_nh_.param<double>("transform_tolerance", tolerance_, 0.01);
  private_nh_.param<int>("queue_size", input_queue_size_, 10);

  // 参数验证
  if (input_queue_size_ <= 0)
  {
    NODELET_WARN("queue_size must be positive, using default value 10");
    input_queue_size_ = 10;
  }
  if (tolerance_ <= 0.0)
  {
    NODELET_WARN("transform_tolerance must be positive, using default value 0.01");
    tolerance_ = 0.01;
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
    NODELET_INFO("No target frame specified, using laser scan frame directly");
  }

  // 创建发布者，使用连接回调实现懒惰订阅
  ros::SubscriberStatusCallback connect_cb = boost::bind(&LaserScanToPointCloudNodelet::connectCb, this);
  pub_ = nh_.advertise<sensor_msgs::PointCloud2>("cloud", 10, connect_cb, connect_cb);

  NODELET_INFO("LaserScanToPointCloud nodelet initialized");
}

void LaserScanToPointCloudNodelet::connectCb()
{
  // 使用互斥锁保护连接状态
  std::lock_guard<std::mutex> lock(connect_mutex_);

  // 检查是否有订阅者
  if (pub_.getNumSubscribers() > 0)
  {
    // 如果还没有订阅输入话题，则开始订阅
    if (!sub_.getSubscriber())
    {
      NODELET_INFO("Got a subscriber to cloud, starting subscriber to scan_in");

      // 使用预先确定的标志，避免重复判断字符串是否为空
      if (use_tf_filter_)
      {
        // 创建消息过滤器（TF2 组件已在 onInit 中创建）
        message_filter_.reset(new MessageFilter(sub_, *tf2_, target_frame_, input_queue_size_, nh_));
        message_filter_->registerCallback(boost::bind(&LaserScanToPointCloudNodelet::scanCallback, this, _1));

        // 订阅激光扫描话题
        sub_.subscribe(nh_, "scan_in", input_queue_size_);
      }
      else
      {
        // 直接订阅，不使用 tf2 过滤
        sub_.subscribe(nh_, "scan_in", input_queue_size_);
        sub_.registerCallback(boost::bind(&LaserScanToPointCloudNodelet::scanCallback, this, _1));
      }
    }
  }
  else
  {
    // 如果没有订阅者，取消订阅输入话题并清理 message_filter
    if (sub_.getSubscriber())
    {
      NODELET_INFO("No subscribers to cloud, shutting down subscriber to scan_in");
      sub_.unsubscribe();
      
      // 清理 message_filter
      if (message_filter_)
      {
        message_filter_.reset();
      }
    }
  }
}

void LaserScanToPointCloudNodelet::scanCallback(const sensor_msgs::LaserScanConstPtr& scan_msg)
{
  // 检查激光扫描数据是否有效
  if (scan_msg->ranges.empty())
  {
    NODELET_WARN_THROTTLE(5.0, "Received empty laser scan, skipping");
    return;
  }

  // 创建输出的点云消息
  sensor_msgs::PointCloud2Ptr cloud_msg(new sensor_msgs::PointCloud2());

  // 使用 laser_geometry 投影激光扫描到点云
  // 这会自动处理所有的几何计算
  projector_.projectLaser(*scan_msg, *cloud_msg);

  // 坐标变换（使用预先确定的标志，性能优化：避免每次回调都进行字符串比较）
  if (use_tf_filter_)
  {
    try
    {
      // 执行坐标变换到目标坐标系
      sensor_msgs::PointCloud2 cloud_transformed;
      tf2_->transform(*cloud_msg, cloud_transformed, target_frame_, ros::Duration(tolerance_));
      *cloud_msg = cloud_transformed;
    }
    catch (tf2::TransformException& ex)
    {
      NODELET_ERROR_STREAM("Transform failure: " << ex.what());
      return;
    }
  }

  // 发布点云消息
  pub_.publish(cloud_msg);
}

}  // namespace pointcloud_to_laserscan

// 导出 nodelet 插件
PLUGINLIB_EXPORT_CLASS(pointcloud_to_laserscan::LaserScanToPointCloudNodelet, nodelet::Nodelet)

