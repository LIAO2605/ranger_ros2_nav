// SPDX-License-Identifier: Apache-2.0
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

#include "dwb_core/exceptions.hpp"
#include "dwb_core/trajectory_critic.hpp"
#include "rclcpp/rclcpp.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace ranger_nav2
{
// Rank DWB samples by path curvature, travel direction and terminal yaw.
// Collision checking and velocity limits stay in Nav2.
class ArrivalCritic final : public dwb_core::TrajectoryCritic
{
  using Parent = dwb_core::TrajectoryCritic;
  using Pose = geometry_msgs::msg::Pose2D;
  using Velocity = nav_2d_msgs::msg::Twist2D;

public:
  void onInit() override
  {
    Parent::onInit();
    auto node = node_.lock();
    if (!node) {
      throw std::runtime_error("ArrivalCritic: node expired");
    }
    auto param = [&](const std::string & key, double fallback) {
        const auto full = dwb_plugin_name_ + "." + key;
        if (!node->has_parameter(full)) {
          node->declare_parameter(full, fallback);
        }
        const auto value = node->get_parameter(full).as_double();
        if (!std::isfinite(value) || value <= 0.0) {
          throw std::invalid_argument("ArrivalCritic: invalid " + full);
        }
        return value;
      };
    tolerance_ = param("xy_goal_tolerance", 0.03);
    approach_ = param(name_ + ".approach_distance", 0.18);
    radius_ = param(name_ + ".min_turn_radius", 0.47644);
    const auto reverse_key = dwb_plugin_name_ + "." + name_ + ".reverse";
    if (!node->has_parameter(reverse_key)) {
      node->declare_parameter(reverse_key, false);
    }
    direction_ = node->get_parameter(reverse_key).as_bool() ? -1.0 : 1.0;
    if (approach_ <= tolerance_) {
      throw std::invalid_argument("ArrivalCritic: approach must start outside goal tolerance");
    }
  }

  void reset() override
  {
    Parent::reset();
    near_ = false;
    final_ = false;
    turning_ = false;
    straight_ = true;
    filtered_ = 0.0;
  }

  bool prepare(
    const Pose & pose, const Velocity & vel, const Pose & goal,
    const nav_2d_msgs::msg::Path2D & plan) override
  {
    const double dx = goal.x - pose.x;
    const double dy = goal.y - pose.y;
    const double distance = std::hypot(dx, dy);
    near_ = distance <= approach_;
    if (!near_) {
      final_ = false;
      return cruise(pose, vel, plan);
    }
    const double c = std::cos(pose.theta), s = std::sin(pose.theta);
    const double along = c * dx + s * dy;
    const double side = c * dy - s * dx;
    const double yaw = goal.theta - pose.theta;
    yaw_error_ = std::atan2(std::sin(yaw), std::cos(yaw));
    distance_ = distance;
    measured_w_ = vel.theta;

    // Let an already straight approach brake inside the window, instead of spinning
    // right at its edge where a few mm of noise can restart translation on every replan.
    const bool rolling_in = vel.x * along > 0.0 && std::abs(vel.x) > 0.01 &&
      std::abs(side) < 0.75 * tolerance_ && std::abs(along) > 0.55 * tolerance_;
    // During a turn tolerate a few mm of scan jitter until the next plan. This
    // only inhibits translation. StoppedGoalChecker still decides arrival.
    const double margin = std::min(0.005, 0.25 * tolerance_);
    const bool was_final = final_;
    final_ = (distance <= tolerance_ && !rolling_in) ||
      (final_ && std::abs(vel.theta) > 0.04 && distance < tolerance_ + margin);
    if (final_) {
      turning_ = false;
      target_x_ = 0.0;
      // Near a half-turn either direction is equivalent. Don't reverse on
      // wrap-around noise while the wheels are still turning into place.
      const double previous = was_final ? target_w_ : vel.theta;
      // Once the requested heading is within the goal tolerance, stop
      // commanding tiny alternating spins.  StoppedGoalChecker still verifies
      // the final heading before reporting success.
      target_w_ = std::abs(yaw_error_) <= 0.035 ? 0.0 : 1.6 * yaw_error_;
      if (std::abs(yaw_error_) > 3.10 && std::abs(previous) > 0.04) {
        target_w_ = std::copysign(target_w_, previous);
      }
      return true;
    }

    // Tight arcs are physically converted to pure spin by the Ranger driver.
    // Prefer a straight finish when the remaining lateral error fits comfortably.
    // A circular arc to (along, side) has radius distance^2 / (2 * |side|).
    // Use different entry and exit thresholds to avoid steering mode chatter.
    const double lateral = distance * distance / (2.0 * radius_);
    const double threshold = turning_ ? 0.40 * tolerance_ + 0.30 * lateral :
      0.72 * tolerance_ + 0.60 * lateral;
    turning_ = direction_ * along <= 0.0 || std::abs(side) > threshold;
    if (turning_) {
      target_x_ = 0.0;
      target_w_ = turnRate(std::atan2(direction_ * side, direction_ * along), vel.theta);
    } else {
      target_x_ = std::clamp(1.35 * along, -0.10, 0.10);
      // Avoid amplifying a millimetre of pose noise into full steering lock
      // in the last few centimetres. Larger offsets take the pivot branch.
      const double correction = std::max(0.0, std::abs(side) - 0.72 * tolerance_);
      const double curvature = std::min(0.70 / radius_,
        2.0 * correction / std::max(0.01, distance * distance));
      target_w_ = std::copysign(curvature, side) * target_x_;
    }
    return true;
  }

  void debrief(const Velocity & cmd) override
  {
    auto node = node_.lock();
    if (near_ && node) {
      RCLCPP_INFO_THROTTLE(
        node->get_logger(), *node->get_clock(), 500,
        "Arrival %s: distance=%.3f m yaw_error=%.3f rad odom_w=%.3f cmd=(%.3f,%.3f)",
        final_ ? "align" : (turning_ ? "turn" : "approach"),
        distance_, yaw_error_, measured_w_, cmd.x, cmd.theta);
    }
  }

  double scoreTrajectory(const dwb_msgs::msg::Trajectory2D & traj) override
  {
    const auto & v = traj.velocity;
    if (direction_ * v.x < 0.0) {
      throw dwb_core::IllegalTrajectoryException(name_, "Wrong travel direction");
    }
    if ((final_ || turning_) && (v.x != 0.0 || v.y != 0.0)) {
      throw dwb_core::IllegalTrajectoryException(name_, "Translation during in-place alignment");
    }
    if (v.x != 0.0 && std::abs(v.x) < radius_ * std::abs(v.theta)) {
      throw dwb_core::IllegalTrajectoryException(name_, "Arc below Ranger steering radius");
    }
    // Prefer a centered wheel over tracking sub-cell noise. Other DWB critics
    // still score path deviation and obstacles, including on straight segments.
    const bool center = !turning_ && !final_ && (near_ ? target_w_ == 0.0 : straight_);
    const double centering = center && v.theta != 0.0 ? 0.80 : 0.0;
    // The steering servo follows angular / linear speed. Discourage changes
    // of that ratio during an arc, not just changes in angular velocity.
    double steering = 0.0;
    if (!near_ && !turning_ && !straight_ && std::abs(v.x) > 0.05 && moving_) {
      steering = 1.3 * std::abs(v.theta / v.x - last_curve_);
    }
    return centering + steering + 90.0 * std::abs(v.x - target_x_) +
           (near_ ? 12.0 : 24.0) * std::abs(v.theta - target_w_);
  }

private:
  double turnRate(double angle, double measured) const
  {
    // At 180 degrees noise can otherwise change the preferred sign every scan.
    const double previous = std::abs(measured) > 0.04 ? measured : target_w_;
    if (std::abs(angle) > 3.05 && std::abs(previous) > 0.04) {
      angle = std::copysign(angle, previous);
    }
    return std::clamp(1.9 * angle, -0.25, 0.25);
  }

  bool cruise(const Pose & pose, const Velocity & vel, const nav_2d_msgs::msg::Path2D & plan)
  {
    // Interpolate a lookahead point on the actual local plan, not a shortcut
    // to the final goal. The intersection works with both dense and sparse paths.
    constexpr double lookahead = 0.75;
    // DWB can include already traversed poses in a cropped plan. Start at
    // its closest segment, so a long tail cannot turn the robot around.
    if (plan.poses.empty()) {
      throw nav2_core::PlannerException("Empty local path");
    }
    double x = plan.poses.front().x - pose.x, y = plan.poses.front().y - pose.y;
    size_t next = 1;
    for (size_t i = 1; i < plan.poses.size(); ++i) {
      const auto & p = plan.poses[i - 1];
      const auto & q = plan.poses[i];
      const double ax = q.x - p.x, ay = q.y - p.y;
      const double len2 = ax * ax + ay * ay;
      if (len2 < 1e-10) {continue;}
      const double t = std::clamp(((pose.x - p.x) * ax + (pose.y - p.y) * ay) / len2, 0.0, 1.0);
      const double px = p.x - pose.x + t * ax, py = p.y - pose.y + t * ay;
      if (px * px + py * py < x * x + y * y) {
        x = px;
        y = py;
        next = i;
      }
      if (std::hypot(q.x - pose.x, q.y - pose.y) > lookahead && std::hypot(x, y) < lookahead) {
        break;
      }
    }
    for (size_t i = next; i < plan.poses.size() && std::hypot(x, y) < lookahead; ++i) {
      const auto & point = plan.poses[i];
      const double nx = point.x - pose.x, ny = point.y - pose.y;
      if (std::hypot(nx, ny) >= lookahead) {
        const double ax = nx - x, ay = ny - y;
        const double a = ax * ax + ay * ay, b = x * ax + y * ay;
        const double delta = lookahead * lookahead - x * x - y * y;
        const double t = (std::sqrt(std::max(0.0, b * b + a * delta)) - b) / a;
        x += t * ax;
        y += t * ay;
        break;
      }
      x = nx;
      y = ny;
    }
    const double d = std::hypot(x, y);
    if (!std::isfinite(d) || d < 1e-4) {
      throw nav2_core::PlannerException("No usable local path");
    }
    const double c = std::cos(pose.theta), s = std::sin(pose.theta);
    const double along = direction_ * (c * x + s * y);
    const double side = direction_ * (c * y - s * x);
    const double bearing = std::atan2(side, along);
    moving_ = direction_ * vel.x > 0.05;
    last_curve_ = moving_ ? vel.theta / vel.x : 0.0;
    const double curvature = 2.0 * side / (d * d);
    // Replans reset DWB critics at 1 Hz. Use measured rotation to finish
    // a pivot before engaging steering even across such a reset.
    const bool pivot = turning_ || (std::abs(vel.x) < 0.01 && std::abs(vel.theta) > 0.08);
    turning_ = std::abs(bearing) > (pivot ? 0.10 : 0.70) ||
      std::abs(curvature) * radius_ > (pivot ? 0.60 : 0.90);
    if (turning_) {
      target_x_ = 0.0;
      target_w_ = turnRate(bearing, vel.theta);
      filtered_ = 0.0;
      straight_ = true;
      return true;
    }
    // Ignore millimetre-scale wobble. Enter a curve only after leaving
    // the wider band, then follow it until the steering can unwind.
    const double band = std::min(0.020, std::max(0.012, 0.035 * d));
    straight_ = std::abs(side) < (straight_ ? band : 0.45 * band);
    const double k = straight_ ? 0.0 : curvature;
    if (straight_ || std::abs(vel.x) < 0.04 || std::abs(k - filtered_) > 0.55) {
      filtered_ = k;
    } else {
      filtered_ += 0.28 * (k - filtered_);
    }
    const double speed = std::min({direction_ > 0 ? 0.30 : 0.12,
      0.10 + 0.40 * std::max(0.0, d - approach_), 0.23 / std::max(0.01, std::abs(filtered_))});
    target_x_ = direction_ * speed;
    target_w_ = speed * filtered_;
    return true;
  }

  double tolerance_{}, approach_{}, radius_{}, target_x_{}, target_w_{};
  double distance_{}, yaw_error_{}, measured_w_{};
  double direction_{1.0}, filtered_{}, last_curve_{};
  bool straight_{true}, moving_{false};
  bool near_{false}, final_{false}, turning_{false};
};
}  // namespace ranger_nav2

PLUGINLIB_EXPORT_CLASS(ranger_nav2::ArrivalCritic, dwb_core::TrajectoryCritic)
