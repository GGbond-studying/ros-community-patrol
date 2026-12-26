#include <gtest/gtest.h>
#include <memory>
#include <ros/ros.h>
#include <tf2_ros/transform_listener.h>
#include "regulated_pure_pursuit_controller/regulated_pure_pursuit_controller.h"

namespace regulated_pure_pursuit_controller
{
    class CollisionStopTest : public ::testing::Test
    {
    protected:
        void SetUp() override
        {
            ros::NodeHandle nh("~");
            nh.setParam("test_costmap/global_frame", "map");
            nh.setParam("test_costmap/robot_base_frame", "base_footprint");
            nh.setParam("test_costmap/update_frequency", 0.0);
            nh.setParam("test_costmap/robot_radius", 0.03);
            nh.setParam("test_costmap/track_unknown_space", false);
            XmlRpc::XmlRpcValue plugins;
            plugins.setSize(0);
            nh.setParam("test_costmap/plugins", plugins);
            nh.setParam("controller/lookahead_dist", 0.15);
            nh.setParam("controller/max_lookahead_dist", 0.30);
            nh.setParam("controller/goal_dist_tol", 0.05);
            nh.setParam("controller/use_cost_regulated_linear_velocity_scaling", false);

            // 用静态 TF 和内存代价地图隔离定位、激光和仿真依赖。
            geometry_msgs::TransformStamped transform;
            transform.header.frame_id = "map";
            transform.child_frame_id = "base_footprint";
            transform.transform.rotation.w = 1.0;
            tf_.setTransform(transform, "test", true);
            costmap_.reset(new costmap_2d::Costmap2DROS("test_costmap", tf_));
            costmap_->stop();
            costmap_->getCostmap()->resizeMap(80, 80, 0.05, -2.0, -2.0);
            costmap_->getCostmap()->resetMap(0, 0, 80, 80);
            controller_.reset(new RegulatedPurePursuitController());
            controller_->initialize("controller", &tf_, costmap_.get());

            std::vector<geometry_msgs::PoseStamped> plan;
            for (int i = 0; i <= 20; ++i) {
                geometry_msgs::PoseStamped pose;
                pose.header.frame_id = "map";
                pose.pose.position.x = i * 0.05;
                pose.pose.orientation.w = 1.0;
                plan.push_back(pose);
            }
            ASSERT_TRUE(controller_->setPlan(plan));
        }

    void addObstacle()
    {
        // 在全局路线前方放置一个 lethal 单元，验证控制器不会继续输出速度。
        unsigned int mx, my;
            ASSERT_TRUE(costmap_->getCostmap()->worldToMap(0.10, 0.0, mx, my));
            costmap_->getCostmap()->setCost(mx, my, costmap_2d::LETHAL_OBSTACLE);
        }

        tf2_ros::Buffer tf_;
        tf2_ros::TransformListener tf_listener_{tf_};
        std::unique_ptr<costmap_2d::Costmap2DROS> costmap_;
        std::unique_ptr<RegulatedPurePursuitController> controller_;
    };

    TEST_F(CollisionStopTest, FreePathProducesForwardCommand)
    {
        geometry_msgs::Twist command;
        ASSERT_TRUE(controller_->computeVelocityCommands(command));
        EXPECT_GT(command.linear.x, 0.0);
        EXPECT_DOUBLE_EQ(command.angular.z, 0.0);
    }

    TEST_F(CollisionStopTest, BehindMapPrefixDoesNotSelectDistantGoal)
    {
        // 模拟 1 Hz 更新交来的路径：车后旧点在小地图外，前方直线可通行。
        costmap_->getCostmap()->resizeMap(20, 20, 0.05, -0.5, -0.5);
        costmap_->getCostmap()->resetMap(0, 0, 20, 20);
        std::vector<geometry_msgs::PoseStamped> plan;
        for (int i = 0; i <= 34; ++i) {
            geometry_msgs::PoseStamped pose;
            pose.header.frame_id = "map";
            pose.pose.orientation.w = 1.0;
            pose.pose.position.x = -0.7 + i * 0.05;
            plan.push_back(pose);
        }
        // 远端路线绕到车后；旧实现会跳过局部直线，直接选中这个终点。
        auto goal = plan.back();
        goal.pose.position.x = -2.0;
        goal.pose.position.y = 2.0;
        plan.push_back(goal);
        for (int update = 0; update < 3; ++update) {
            ASSERT_TRUE(controller_->setPlan(plan));
            geometry_msgs::Twist command;
            ASSERT_TRUE(controller_->computeVelocityCommands(command));
            EXPECT_GT(command.linear.x, 0.0);
            EXPECT_NEAR(command.angular.z, 0.0, 1e-9);
            EXPECT_FALSE(controller_->isGoalReached());
        }
    }

    TEST_F(CollisionStopTest, ClosedRouteDoesNotFinishAtStart)
    {
        std::vector<geometry_msgs::PoseStamped> plan;
        for (const auto& point : std::vector<std::pair<double, double>>{
                 {0.0, 0.0}, {1.0, 0.0}, {1.0, 1.0}, {0.0, 1.0}, {0.02, 0.0}}) {
            geometry_msgs::PoseStamped pose;
            pose.header.frame_id = "map";
            pose.pose.orientation.w = 1.0;
            pose.pose.position.x = point.first;
            pose.pose.position.y = point.second;
            plan.push_back(pose);
        }
        ASSERT_TRUE(controller_->setPlan(plan));
        geometry_msgs::Twist command;
        ASSERT_TRUE(controller_->computeVelocityCommands(command));
        EXPECT_FALSE(controller_->isGoalReached());
        EXPECT_GT(command.linear.x, 0.0);
    }

    TEST_F(CollisionStopTest, DenseFinalSegmentCanFinish)
    {
        // 路径仍保留身后 0.5 m 的密集采样点，不能用点数阻止终点完成。
        std::vector<geometry_msgs::PoseStamped> plan;
        for (int i = 0; i <= 100; ++i) {
            geometry_msgs::PoseStamped pose;
            pose.header.frame_id = "map";
            pose.pose.orientation.w = 1.0;
            pose.pose.position.x = -0.5 + i * 0.005;
            plan.push_back(pose);
        }
        ASSERT_TRUE(controller_->setPlan(plan));
        geometry_msgs::Twist command;
        ASSERT_TRUE(controller_->computeVelocityCommands(command));
        EXPECT_TRUE(controller_->isGoalReached());
        EXPECT_DOUBLE_EQ(command.linear.x, 0.0);
        EXPECT_DOUBLE_EQ(command.angular.z, 0.0);
    }

    TEST_F(CollisionStopTest, CollisionReturnsFailureAndZeroCommand)
    {
        addObstacle();
        geometry_msgs::Twist command;
        command.linear.x = 1.0;
        command.angular.z = 1.0;
        EXPECT_FALSE(controller_->computeVelocityCommands(command));
        EXPECT_DOUBLE_EQ(command.linear.x, 0.0);
        EXPECT_DOUBLE_EQ(command.angular.z, 0.0);
    }

    TEST_F(CollisionStopTest, MbfReportsCollisionAndClearsPreviousCommand)
    {
        addObstacle();
        geometry_msgs::PoseStamped pose;
        geometry_msgs::TwistStamped velocity, command;
        command.twist.linear.x = 1.0;
        command.twist.angular.z = 1.0;
        std::string message;
        EXPECT_EQ(mbf_msgs::ExePathResult::COLLISION,
                  controller_->computeVelocityCommands(pose, velocity, command, message));
        EXPECT_DOUBLE_EQ(command.twist.linear.x, 0.0);
        EXPECT_DOUBLE_EQ(command.twist.angular.z, 0.0);
        EXPECT_EQ("Collision detected ahead", message);
    }

    TEST_F(CollisionStopTest, UnknownSpaceReturnsFailureAndZeroCommand)
    {
        unsigned int mx, my;
        ASSERT_TRUE(costmap_->getCostmap()->worldToMap(0.10, 0.0, mx, my));
        costmap_->getCostmap()->setCost(mx, my, costmap_2d::NO_INFORMATION);
        geometry_msgs::Twist command;
        EXPECT_FALSE(controller_->computeVelocityCommands(command));
        EXPECT_DOUBLE_EQ(command.linear.x, 0.0);
        EXPECT_DOUBLE_EQ(command.angular.z, 0.0);
    }

    TEST_F(CollisionStopTest, FootprintOutsideMapReturnsFailureAndZeroCommand)
    {
        costmap_->getCostmap()->resizeMap(80, 80, 0.05, -0.01, -2.0);
        costmap_->getCostmap()->resetMap(0, 0, 80, 80);
        geometry_msgs::Twist command;
        EXPECT_FALSE(controller_->computeVelocityCommands(command));
        EXPECT_DOUBLE_EQ(command.linear.x, 0.0);
        EXPECT_DOUBLE_EQ(command.angular.z, 0.0);
    }
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "test_collision_stop");
    testing::InitGoogleTest(&argc, argv);
    ros::AsyncSpinner spinner(1);
    spinner.start();
    return RUN_ALL_TESTS();
}
