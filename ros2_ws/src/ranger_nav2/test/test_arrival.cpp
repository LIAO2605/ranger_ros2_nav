// SPDX-License-Identifier: Apache-2.0
// Exercise the installed DWB plugin without a controller server, cmd_vel publisher or chassis.
#include <algorithm>
#include <cmath>
#include <deque>
#include <memory>
#include <utility>
#include <tuple>

#include "dwb_core/dwb_local_planner.hpp"
#include "gtest/gtest.h"
#include "nav2_core/exceptions.hpp"
#include "nav2_controller/plugins/stopped_goal_checker.hpp"

namespace
{
using Pose = geometry_msgs::msg::PoseStamped;
using Twist = geometry_msgs::msg::Twist;
constexpr double degree = 3.141592653589793 / 180.0;

Pose pose(double x, double y, double yaw)
{
  Pose p;
  p.header.frame_id = "odom";
  p.pose.position.x = x;
  p.pose.position.y = y;
  p.pose.orientation.z = std::sin(yaw / 2);
  p.pose.orientation.w = std::cos(yaw / 2);
  return p;
}

class Arrival : public testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    const char * args[] = {"arrival_test", "--ros-args", "--params-file",
      "config/nav2_params.yaml", "--log-level", "error"};
    rclcpp::init(6, args);
  }

  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    node = std::make_shared<rclcpp_lifecycle::LifecycleNode>("controller_server");
    map = std::make_shared<nav2_costmap_2d::Costmap2DROS>("local_costmap");
    map->configure();
    auto * grid = map->getCostmap();
    grid->resizeMap(200, 200, 0.03, -3.0, -3.0);
    std::fill_n(grid->getCharMap(), 200 * 200, nav2_costmap_2d::FREE_SPACE);
    checker.initialize(node, "general_goal_checker", map);
    controller.configure(node, "FollowPath", map->getTfBuffer(), map);
    controller.activate();
  }

  void TearDown() override
  {
    controller.deactivate();
    controller.cleanup();
    map->cleanup();
  }

  void replan(const Pose & current, const Pose & goal)
  {
    nav_msgs::msg::Path path;
    path.header = current.header;
    path.poses = {current, goal};
    controller.setPlan(path);
    checker.reset();
  }

  void drive(double dx, double dy, double angle, double limit_s, int max_reversals)
  {
    SCOPED_TRACE(testing::Message() << dx << ", " << dy << ", " << angle);
    const auto end = pose(dx, dy, angle * degree);
    double x = 0, y = 0, a = 0, v = 0, w = 0, smoothed_v = 0, smoothed_w = 0;
    int direction = 0, reversals = 0, hold = 0;
    bool spinning = false;
    constexpr double dt = 0.05;
    std::deque<std::pair<double, double>> delay(2, {0.0, 0.0});
    for (int t = 0; t * dt < limit_s; ++t) {
      // 10 Hz pose updates with 2 mm / 0.3 degree noise, replanning at 1 Hz.
      const auto i = t / 2;
      const auto current = pose(
        x + 0.002 * std::sin(0.9 * i), y + 0.002 * std::cos(1.3 * i),
        a + 0.3 * degree * std::sin(1.2 * i));
      if (t % 20 == 0) {
        replan(current, end);
      }
      Twist vel;
      vel.linear.x = v;
      vel.angular.z = w;
      if (checker.isGoalReached(current.pose, end.pose, vel)) {
        EXPECT_LE(reversals, max_reversals);
        EXPECT_LE(std::hypot(dx - x, dy - y), 0.033);
        EXPECT_LE(std::abs(std::remainder(angle * degree - a, 360 * degree)), 2.4 * degree);
        return;
      }
      const auto cmd = controller.computeVelocityCommands(current, vel, &checker).twist;
      ASSERT_GE(cmd.linear.x, 0.0);
      ASSERT_LE(std::abs(cmd.angular.z), 0.250001);
      // Model the existing smoother, a 100 ms command lag and 150 ms steering transition.
      smoothed_v += std::clamp(cmd.linear.x - smoothed_v, -0.030, 0.025);
      smoothed_w += std::clamp(cmd.angular.z - smoothed_w, -0.05, 0.05);
      delay.emplace_back(smoothed_v, smoothed_w);
      std::tie(v, w) = delay.front();
      delay.pop_front();
      const bool spin = std::abs(v) < 0.47644 * std::abs(w);
      if (spin != spinning) {
        spinning = spin;
        hold = 3;
      }
      if (hold > 0) {
        --hold;
        v = w = 0;
      }
      if (spinning) {v = 0;}
      if (std::abs(w) > 0.005) {
        const int sign = w > 0 ? 1 : -1;
        if (direction && direction != sign) {++reversals;}
        direction = sign;
      }
      x += dt * v * std::cos(a + 0.5 * dt * w);
      y += dt * v * std::sin(a + 0.5 * dt * w);
      a += dt * w;
    }
    FAIL() << "Did not settle in " << limit_s << " simulated seconds";
  }

  std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> map;
  nav2_controller::StoppedGoalChecker checker;
  dwb_core::DWBLocalPlanner controller;
};

TEST_F(Arrival, SettleWithoutHunting)
{
  drive(0.15, 0.02, -40, 8.0, 1);
  drive(0.11, 0.035, -15, 8.0, 1);
  drive(0.04, 0.015, 0, 3.0, 1);
  drive(0.015, -0.005, 180, 15.0, 0);
  drive(0.0, 0.10, 90, 11.0, 1);
  // With forward-only travel, the opposite parking direction needs a half-turn.
  drive(0.0, 0.10, -90, 24.0, 1);
}

TEST_F(Arrival, StraightRouteRejectsSmallPoseJitter)
{
  drive(1.60, 0.0, 0, 10.0, 0);
  const auto goal = pose(1.6, 0.0, 0.0);
  nav_msgs::msg::Path path;
  path.header = goal.header;
  // Include a traversed tail longer than the lookahead.
  for (int i = -20; i <= 32; ++i) {
    path.poses.push_back(pose(0.05 * i, 0, 0));
  }
  controller.setPlan(path);
  Twist vel;
  vel.linear.x = 0.3;
  for (int i = 0; i < 20; ++i) {
    const auto now = pose(0.015 * i, 0.005 * std::cos(i), 0.5 * degree * std::sin(i));
    const auto cmd = controller.computeVelocityCommands(now, vel, &checker).twist;
    ASSERT_GT(cmd.linear.x, 0.0);
    ASSERT_NEAR(cmd.angular.z, 0.0, 1e-6);
  }
}

TEST_F(Arrival, BehindMeansPivotAndCornerMeansArc)
{
  const auto start = pose(0.0, 0.0, 0.0);
  for (double distance : {-0.10, -0.7}) {
    replan(start, pose(distance, 0, 0));
    const auto cmd = controller.computeVelocityCommands(start, Twist{}, &checker).twist;
    EXPECT_DOUBLE_EQ(cmd.linear.x, 0.0);
    EXPECT_GT(std::abs(cmd.angular.z), 0.0);
  }
  for (double sign : {-1.0, 1.0}) {
    nav_msgs::msg::Path path;
    path.header = start.header;
    path.poses = {start, pose(0.68, 0, 0), pose(0.68, sign * 1.2, sign * 90 * degree)};
    controller.setPlan(path);
    const auto cmd = controller.computeVelocityCommands(start, Twist{}, &checker).twist;
    EXPECT_GT(cmd.linear.x, 0.0);
    EXPECT_GT(sign * cmd.angular.z, 0.0);
    EXPECT_GE(cmd.linear.x, 0.47644 * std::abs(cmd.angular.z));
  }
}

TEST_F(Arrival, NoTranslationDuringFinalTurnOrFalseSuccessAfterDrift)
{
  const auto goal = pose(0.02, 0.0, 0.4);
  const auto start = pose(0, 0, 0);
  replan(start, goal);
  EXPECT_FALSE(checker.isGoalReached(start.pose, goal.pose, Twist{}));
  const auto cmd = controller.computeVelocityCommands(start, Twist{}, &checker).twist;
  EXPECT_DOUBLE_EQ(cmd.linear.x, 0.0);
  EXPECT_GT(cmd.angular.z, 0.0);
  EXPECT_FALSE(checker.isGoalReached(pose(-0.02, 0, 0.4).pose, goal.pose, Twist{}));
}

TEST_F(Arrival, ObstacleStillBlocksMotion)
{
  const auto current = pose(0, 0, 0);
  replan(current, pose(0.12, 0, 0.2));
  std::fill_n(map->getCostmap()->getCharMap(), 200 * 200, nav2_costmap_2d::LETHAL_OBSTACLE);
  EXPECT_THROW(
    controller.computeVelocityCommands(current, Twist{}, &checker), nav2_core::PlannerException);
}
}  // namespace
