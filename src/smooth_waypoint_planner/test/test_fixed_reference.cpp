#include <gtest/gtest.h>
#include <ros/ros.h>
#include <std_srvs/Trigger.h>

#include "smooth_waypoint_planner/smooth_waypoint_planner.h"

namespace smooth_waypoint_planner
{
namespace
{
geometry_msgs::PoseStamped Pose(double x, double y)
{
  geometry_msgs::PoseStamped pose;
  pose.header.frame_id = "map";
  pose.header.stamp = ros::Time::now();
  pose.pose.position.x = x;
  pose.pose.position.y = y;
  pose.pose.orientation.w = 1.0;
  return pose;
}

// 回调在测试线程中处理，测试路线与实际仿真完全隔离。
void Deliver(const ros::Publisher &publisher, const nav_msgs::Path &path)
{
  publisher.publish(path);
  ros::WallDuration(0.05).sleep();
  ros::spinOnce();
}

TEST(FixedReferenceTest, ReplanningResumeRouteUpdateAndReset)
{
  ros::NodeHandle nh("~");
  nh.setParam("planner/waypoint_file", "");
  nh.setParam("planner/waypoints_topic", nh.resolveName("route"));
  nh.setParam("planner/corner_blend_distance", 0.05);
  SmoothWaypointPlanner planner("planner", nullptr);
  ros::Publisher publisher = nh.advertise<nav_msgs::Path>("route", 1, true);
  const ros::WallTime deadline = ros::WallTime::now() + ros::WallDuration(3.0);
  while (publisher.getNumSubscribers() == 0U && ros::WallTime::now() < deadline) {
    ros::WallDuration(0.01).sleep();
  }
  ASSERT_GT(publisher.getNumSubscribers(), 0U);
  nav_msgs::Path route;
  route.header.frame_id = "map";
  route.poses = {Pose(0, 0), Pose(2, 0), Pose(2, 2), Pose(0, 2), Pose(0.01, 0)};
  Deliver(publisher, route);

  std::vector<geometry_msgs::PoseStamped> original, remaining, resumed;
  ASSERT_TRUE(planner.makePlan(Pose(0, 0), Pose(0.01, 0), original));
  ASSERT_GT(original.size(), 50U);
  ASSERT_TRUE(planner.makePlan(Pose(0.7, 0.05), Pose(0.01, 0), remaining));
  ASSERT_LT(remaining.size(), original.size());
  const std::size_t offset = original.size() - remaining.size();
  for (std::size_t i = 0U; i < remaining.size(); ++i) {
    EXPECT_DOUBLE_EQ(remaining[i].pose.position.x, original[offset + i].pose.position.x);
    EXPECT_DOUBLE_EQ(remaining[i].pose.position.y, original[offset + i].pose.position.y);
    EXPECT_DOUBLE_EQ(remaining[i].pose.orientation.z, original[offset + i].pose.orientation.z);
  }
  // 相同路线重新发布、goal 时间戳及机器人朝向变化模拟暂停后的恢复。
  Deliver(publisher, route);
  auto rotated = Pose(0.7, 0.05);
  rotated.pose.orientation.w = 0.0;
  rotated.pose.orientation.z = 1.0;
  ASSERT_TRUE(planner.makePlan(rotated, Pose(0.01, 0), resumed));
  ASSERT_EQ(resumed.size(), remaining.size());
  EXPECT_DOUBLE_EQ(resumed.front().pose.position.x, remaining.front().pose.position.x);

  // 重新开始同一任务必须恢复整条参考曲线，不能沿用上次进度。
  ros::ServiceClient client = nh.serviceClient<std_srvs::Trigger>("planner/reset_reference_path");
  std_srvs::Trigger reset;
  ros::AsyncSpinner spinner(1);
  spinner.start();
  ASSERT_TRUE(client.call(reset));
  ASSERT_TRUE(reset.response.success);
  spinner.stop();
  ASSERT_TRUE(planner.makePlan(Pose(0, 0), Pose(0.01, 0), resumed));
  EXPECT_EQ(resumed.size(), original.size());

  // 几何终点变化和真实路线更新都会创建新参考曲线。
  ASSERT_TRUE(planner.makePlan(Pose(0.7, 0.05), Pose(0.2, 0), resumed));
  EXPECT_DOUBLE_EQ(resumed.front().pose.position.x, 0.7);
  EXPECT_DOUBLE_EQ(resumed.back().pose.position.x, 0.2);
  route.poses[1] = Pose(3, 0);
  Deliver(publisher, route);
  ASSERT_TRUE(planner.makePlan(Pose(0.9, 0.05), Pose(0.2, 0), resumed));
  EXPECT_DOUBLE_EQ(resumed.front().pose.position.x, 0.9);
}
}  // namespace
}  // namespace smooth_waypoint_planner

int main(int argc, char **argv)
{
  ros::init(argc, argv, "test_fixed_reference");
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
