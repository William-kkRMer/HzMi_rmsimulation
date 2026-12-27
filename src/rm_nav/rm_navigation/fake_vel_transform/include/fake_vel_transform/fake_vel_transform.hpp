#ifndef FAKE_VEL_TRANSFORM__FAKE_VEL_TRANSFORM_HPP_
#define FAKE_VEL_TRANSFORM__FAKE_VEL_TRANSFORM_HPP_

#include <message_filters/subscriber.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/create_timer_ros.h>
#include <tf2_ros/message_filter.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/publisher.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/subscription.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace fake_vel_transform
{
class FakeVelTransform : public rclcpp::Node
{
public:
  explicit FakeVelTransform(const rclcpp::NodeOptions & options);

private:
  void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg);

  void localPoseCallback(const nav_msgs::msg::Path::SharedPtr msg);

  void publishTransform();

  // Subscriber with tf2 message_filter
  std::string target_frame_;
  std::shared_ptr<tf2_ros::Buffer> tf2_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf2_listener_;

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr local_pose_sub_;

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_chassis_pub_;

  // Broadcast tf from base_link to base_link_fake
  rclcpp::TimerBase::SharedPtr tf_timer_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  // ★★★ 2026-11-12：心跳计数（否则它停发 TF 时只能从别人的报错里发现）
  size_t tf_count_{0};        // 已发 base_link→base_link_fake 帧数
  size_t cmd_count_{0};       // 已收到 /cmd_vel 条数
  size_t relay_count_{0};     // 已转发到 /cmd_vel_chassis 条数
  rclcpp::TimerBase::SharedPtr hb_timer_;

  geometry_msgs::msg::PoseStamped planner_local_pose_;
  double current_angle_;
  double base_link_angle_;
  float spin_speed_;
  bool chassis_yaw_zero_{false};   // true ⇒ 解耦但不下发底盘自转（w 恒 0）
  // ★ 2026-12-23：TF 戳前瞻（秒）改为参数（原来硬编码 0.04）。
  //   launch 的 `tf_stamp_ahead` 同时喂给本节点（base_link→base_link_fake）与
  //   zlio_tf_adapter（odom→base_link）；链上最新可用时刻取较旧的那条 ⇒ 必须同值。
  double stamp_ahead_{0.04};
};

}  // namespace fake_vel_transform

#endif  // FAKE_VEL_TRANSFORM__FAKE_VEL_TRANSFORM_HPP_
