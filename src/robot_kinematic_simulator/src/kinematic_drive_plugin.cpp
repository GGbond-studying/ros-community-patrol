#include <cmath>
#include <functional>
#include <memory>
#include <string>

#include <gazebo/common/Events.hh>
#include <gazebo/common/Plugin.hh>
#include <gazebo/physics/physics.hh>
#include <geometry_msgs/Twist.h>
#include <geometry_msgs/TransformStamped.h>
#include <nav_msgs/Odometry.h>
#include <ros/callback_queue.h>
#include <ros/ros.h>
#include <sensor_msgs/JointState.h>
#include <tf2_ros/transform_broadcaster.h>

#include "robot_kinematic_simulator/planar_kinematics.h"

namespace gazebo
{
class KinematicDrivePlugin : public ModelPlugin
{
public:
  ~KinematicDrivePlugin() override
  {
    update_connection_.reset();
    subscriber_.shutdown();
    queue_.clear();
    if (node_) {
      node_->shutdown();
    }
  }

  void Load(physics::ModelPtr model, sdf::ElementPtr sdf) override
  {
    if (!ros::isInitialized()) {
      gzerr << "KinematicDrivePlugin requires gazebo_ros_api_plugin\n";
      return;
    }
    model_ = model;
    odom_frame_ = Read<std::string>(sdf, "odometryFrame", "odom");
    base_frame_ = Read<std::string>(sdf, "robotBaseFrame", "base_footprint");
    timeout_ = Read<double>(sdf, "commandTimeout", 0.5);
    publish_rate_ = Read<double>(sdf, "odometryRate", 50.0);
    wheel_separation_ = Read<double>(sdf, "wheelSeparation", 0.128);
    wheel_radius_ = Read<double>(sdf, "wheelDiameter", 0.048) * 0.5;
    if (!std::isfinite(timeout_) || timeout_ <= 0.0 ||
      !std::isfinite(publish_rate_) || publish_rate_ <= 0.0 ||
      !std::isfinite(wheel_separation_) || wheel_separation_ <= 0.0 ||
      !std::isfinite(wheel_radius_) || wheel_radius_ <= 0.0 ||
      odom_frame_.empty() || base_frame_.empty() || odom_frame_ == base_frame_)
    {
      gzerr << "KinematicDrivePlugin has invalid parameters\n";
      return;
    }
    left_name_ = Read<std::string>(sdf, "leftJoint", "wheel_left_joint");
    right_name_ = Read<std::string>(sdf, "rightJoint", "wheel_right_joint");
    left_joint_ = model_->GetJoint(left_name_);
    right_joint_ = model_->GetJoint(right_name_);
    node_.reset(new ros::NodeHandle(Read<std::string>(sdf, "robotNamespace", "")));
    // 在世界更新回调中处理订阅消息，避免控制输入与积分同时改写状态。
    node_->setCallbackQueue(&queue_);
    subscriber_ = node_->subscribe(Read<std::string>(sdf, "commandTopic", "cmd_vel"),
      1, &KinematicDrivePlugin::Command, this);
    odom_pub_ = node_->advertise<nav_msgs::Odometry>(
      Read<std::string>(sdf, "odometryTopic", "odom"), 1);
    joint_pub_ = node_->advertise<sensor_msgs::JointState>("joint_states", 1);
    broadcaster_.reset(new tf2_ros::TransformBroadcaster());
    // static 仅关闭刚体运动求解；模型几何和传感器继续用于显示与观测。
    // 通过位姿积分驱动车体，每个仿真步写入计算结果。
    model_->SetStatic(true);
    for (const auto &link : model_->GetLinks()) {
      link->SetGravityMode(false);
    }
    Reset();
    update_connection_ = event::Events::ConnectWorldUpdateBegin(
      std::bind(&KinematicDrivePlugin::Update, this));
    ROS_INFO("Kinematic drive loaded for %s: world pose -> %s -> %s",
      model_->GetName().c_str(), odom_frame_.c_str(), base_frame_.c_str());
  }

  void Reset() override
  {
    if (!model_) {
      return;
    }
    linear_ = angular_ = 0.0;
    left_angle_ = right_angle_ = 0.0;
    queue_.clear();
    last_update_ = last_command_ = last_publish_ = model_->GetWorld()->SimTime();
  }

private:
  template<typename T>
  static T Read(const sdf::ElementPtr &sdf, const std::string &name, const T &fallback)
  {
    return sdf->HasElement(name) ? sdf->Get<T>(name) : fallback;
  }

  void Command(const geometry_msgs::Twist::ConstPtr &message)
  {
    // 遇到 NaN 或无穷大输入时将速度归零，防止污染模型坐标。
    if (!std::isfinite(message->linear.x) || !std::isfinite(message->angular.z)) {
      linear_ = angular_ = 0.0;
      ROS_WARN_THROTTLE(1.0, "Kinematic drive rejected non-finite cmd_vel");
      return;
    }
    linear_ = message->linear.x;
    angular_ = message->angular.z;
    last_command_ = model_->GetWorld()->SimTime();
  }

  void Update()
  {
    const common::Time now = model_->GetWorld()->SimTime();
    const double dt = (now - last_update_).Double();
    if (dt < 0.0) {
      Reset();
      return;
    }
    queue_.callAvailable(ros::WallDuration(0));
    if ((now - last_command_).Double() > timeout_) {
      linear_ = angular_ = 0.0;
    }
    if (dt <= 0.0) {
      return;
    }
    last_update_ = now;
    auto pose = model_->WorldPose();
    const auto next = robot_kinematic_simulator::Integrate(
      {pose.Pos().X(), pose.Pos().Y(), pose.Rot().Yaw()}, linear_, angular_, dt);
    // 使用当前平面位置和原出生高度，保持零横滚、零俯仰。
    pose.Pos().X(next.x);
    pose.Pos().Y(next.y);
    pose.Rot() = ignition::math::Quaterniond(0, 0, next.yaw);
    model_->SetWorldPose(pose);
    // 刚体速度保持为零，防止 ODE 在已积分的位姿上再推进一次。
    // 实际控制速度写入 odom.twist，车体运动由前面的积分负责。
    model_->SetLinearVel(ignition::math::Vector3d::Zero);
    model_->SetAngularVel(ignition::math::Vector3d::Zero);
    const double left_speed = (linear_ - angular_ * wheel_separation_ * 0.5) / wheel_radius_;
    const double right_speed = (linear_ + angular_ * wheel_separation_ * 0.5) / wheel_radius_;
    left_angle_ = std::remainder(left_angle_ + left_speed * dt, 2.0 * M_PI);
    right_angle_ = std::remainder(right_angle_ + right_speed * dt, 2.0 * M_PI);
    // static 多连杆模型调用 SetPosition 可能连带移动关节的父连杆，
    // 因此轮角只发布到 joint_states，不用关节位置更新改变车体。
    if ((now - last_publish_).Double() >= 1.0 / publish_rate_) {
      last_publish_ = now;
      Publish(pose, now, left_speed, right_speed);
    }
  }

  void Publish(const ignition::math::Pose3d &pose, const common::Time &now,
    double left_speed, double right_speed)
  {
    nav_msgs::Odometry odom;
    odom.header.stamp = ros::Time(now.sec, now.nsec);
    odom.header.frame_id = odom_frame_;
    odom.child_frame_id = base_frame_;
    // odom 与 world 共用原点，模型出生平移直接计入里程计。
    odom.pose.pose.position.x = pose.Pos().X();
    odom.pose.pose.position.y = pose.Pos().Y();
    odom.pose.pose.position.z = pose.Pos().Z();
    odom.pose.pose.orientation.x = pose.Rot().X();
    odom.pose.pose.orientation.y = pose.Rot().Y();
    odom.pose.pose.orientation.z = pose.Rot().Z();
    odom.pose.pose.orientation.w = pose.Rot().W();
    odom.twist.twist.linear.x = linear_;
    odom.twist.twist.angular.z = angular_;
    odom_pub_.publish(odom);
    geometry_msgs::TransformStamped transform;
    transform.header = odom.header;
    transform.child_frame_id = base_frame_;
    transform.transform.translation.x = pose.Pos().X();
    transform.transform.translation.y = pose.Pos().Y();
    transform.transform.translation.z = pose.Pos().Z();
    transform.transform.rotation = odom.pose.pose.orientation;
    broadcaster_->sendTransform(transform);
    sensor_msgs::JointState joints;
    joints.header.stamp = odom.header.stamp;
    joints.name = {left_name_, right_name_};
    joints.position = {left_angle_, right_angle_};
    joints.velocity = {left_speed, right_speed};
    joint_pub_.publish(joints);
  }

  physics::ModelPtr model_;
  physics::JointPtr left_joint_, right_joint_;
  event::ConnectionPtr update_connection_;
  std::unique_ptr<ros::NodeHandle> node_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> broadcaster_;
  ros::CallbackQueue queue_;
  ros::Subscriber subscriber_;
  ros::Publisher odom_pub_, joint_pub_;
  std::string odom_frame_, base_frame_, left_name_, right_name_;
  common::Time last_update_, last_command_, last_publish_;
  double linear_ = 0.0, angular_ = 0.0, left_angle_ = 0.0, right_angle_ = 0.0;
  double timeout_ = 0.5, publish_rate_ = 50.0, wheel_separation_ = 0.128, wheel_radius_ = 0.024;
};
GZ_REGISTER_MODEL_PLUGIN(KinematicDrivePlugin)
}  // namespace gazebo
