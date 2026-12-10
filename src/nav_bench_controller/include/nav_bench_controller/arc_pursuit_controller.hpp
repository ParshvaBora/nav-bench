// Arc Pursuit: a Nav2 controller plugin written for this benchmark.
//
// Pure pursuit for path tracking, plus a fan of collision-checked arcs evaluated against the
// local costmap each cycle, so the robot bends around (or stops for) people and obstacles the
// global plan did not know about. Speed is regulated in tight turns, near obstacles and near
// the goal; commands are rate limited. The maths lives in arc_pursuit_core.hpp.
//
// Nav2 (Lyrical) calls computeVelocityCommands() at controller_frequency (20 Hz) with the robot
// pose and the global plan already pruned and transformed into the costmap frame (odom).
#ifndef NAV_BENCH_CONTROLLER__ARC_PURSUIT_CONTROLLER_HPP_
#define NAV_BENCH_CONTROLLER__ARC_PURSUIT_CONTROLLER_HPP_

#include <memory>
#include <optional>
#include <string>

#include "nav2_core/controller.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav_bench_controller/arc_pursuit_core.hpp"
#include "rclcpp/rclcpp.hpp"

namespace nav_bench_controller
{

class ArcPursuitController : public nav2_core::Controller
{
public:
  ArcPursuitController() = default;
  ~ArcPursuitController() override = default;

  void configure(
    const nav2::LifecycleNode::WeakPtr & parent, std::string name,
    nav2::TransformBuffer::SharedPtr tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;
  void cleanup() override;
  void activate() override;
  void deactivate() override;
  void newPathReceived(const nav_msgs::msg::Path & raw_global_path) override;

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker,
    const nav_msgs::msg::Path & transformed_global_plan,
    const geometry_msgs::msg::PoseStamped & global_goal) override;

  void setSpeedLimit(const double & speed_limit, const bool & percentage) override;

protected:
  void resetState();
  double goalYaw(
    const geometry_msgs::msg::PoseStamped & global_goal, const nav_msgs::msg::Path & plan);
  geometry_msgs::msg::TwistStamped makeCommand(
    const geometry_msgs::msg::PoseStamped & pose, double v, double w, double dt);

  std::string plugin_name_;
  rclcpp::Logger logger_{rclcpp::get_logger("ArcPursuitController")};
  rclcpp::Clock::SharedPtr clock_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  nav2::TransformBuffer::SharedPtr tf_;

  // limits
  double max_linear_vel_{0.45};
  double max_angular_vel_{1.9};
  double speed_limit_{0.45};
  double linear_accel_{1.0};
  double linear_decel_{2.5};
  double angular_accel_{2.0};
  // pure pursuit
  double lookahead_time_{1.5};
  double min_lookahead_{0.35};
  double max_lookahead_{0.9};
  // turning on the spot
  double rotate_to_path_angle_{0.785};
  double rotate_gain_{1.5};
  double min_rotate_vel_{0.3};
  // speed regulation
  double min_turn_radius_{0.9};
  double min_turn_speed_{0.18};
  double approach_dist_{0.6};
  double min_approach_speed_{0.08};
  double proximity_min_factor_{0.4};
  // obstacle handling
  arc::SelectParams select_;
  double blocked_patience_{2.5};

  // state
  double last_v_{0.0};
  double last_w_{0.0};
  std::optional<rclcpp::Time> last_time_;
  std::optional<rclcpp::Time> blocked_since_;
  bool rotating_to_path_{false};
  bool warned_frames_{false};
};

}  // namespace nav_bench_controller

#endif  // NAV_BENCH_CONTROLLER__ARC_PURSUIT_CONTROLLER_HPP_
