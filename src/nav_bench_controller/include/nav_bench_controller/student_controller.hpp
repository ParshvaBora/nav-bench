// Your own Nav2 controller plugin. Nav2 calls computeVelocityCommands() at
// controller_frequency (20 Hz) with the robot pose and the global plan already
// pruned and transformed into the robot's odom frame by the PathHandler.
//
// The skeleton compiles, loads in Nav2 and drives NOTHING (zero velocity):
// writing the control law is the exercise. See README "Write your own controller".
#ifndef NAV_BENCH_CONTROLLER__STUDENT_CONTROLLER_HPP_
#define NAV_BENCH_CONTROLLER__STUDENT_CONTROLLER_HPP_

#include <memory>
#include <string>

#include "nav2_core/controller.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "rclcpp/rclcpp.hpp"

namespace nav_bench_controller
{

class StudentController : public nav2_core::Controller
{
public:
  StudentController() = default;
  ~StudentController() override = default;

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
  std::string plugin_name_;
  rclcpp::Logger logger_{rclcpp::get_logger("StudentController")};
  rclcpp::Clock::SharedPtr clock_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  nav2::TransformBuffer::SharedPtr tf_;

  // Parameters (read in configure(), namespaced as FollowPath.<name>)
  double max_linear_vel_{0.5};
  double max_angular_vel_{1.9};
  double speed_limit_{0.5};
};

}  // namespace nav_bench_controller

#endif  // NAV_BENCH_CONTROLLER__STUDENT_CONTROLLER_HPP_
