#include "nav_bench_controller/student_controller.hpp"

#include <algorithm>

#include "nav2_core/controller_exceptions.hpp"
#include "nav2_ros_common/node_utils.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace nav_bench_controller
{

void StudentController::configure(
  const nav2::LifecycleNode::WeakPtr & parent, std::string name,
  nav2::TransformBuffer::SharedPtr tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  auto node = parent.lock();
  if (!node) {
    throw nav2_core::ControllerException("Unable to lock parent node");
  }
  plugin_name_ = name;
  logger_ = node->get_logger();
  clock_ = node->get_clock();
  costmap_ros_ = costmap_ros;
  tf_ = tf;

  max_linear_vel_ = node->declare_or_get_parameter(plugin_name_ + ".max_linear_vel", 0.5);
  max_angular_vel_ = node->declare_or_get_parameter(plugin_name_ + ".max_angular_vel", 1.9);
  speed_limit_ = max_linear_vel_;
  RCLCPP_INFO(logger_, "StudentController '%s' configured (v_max %.2f, w_max %.2f)",
    plugin_name_.c_str(), max_linear_vel_, max_angular_vel_);
}

void StudentController::cleanup() {}
void StudentController::activate() {}
void StudentController::deactivate() {}

void StudentController::newPathReceived(const nav_msgs::msg::Path & /*raw_global_path*/)
{
  // Called when the planner produces a new global path. Optional to use.
}

geometry_msgs::msg::TwistStamped StudentController::computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped & pose,
  const geometry_msgs::msg::Twist & /*velocity*/,
  nav2_core::GoalChecker * /*goal_checker*/,
  const nav_msgs::msg::Path & transformed_global_plan,
  const geometry_msgs::msg::PoseStamped & /*global_goal*/)
{
  if (transformed_global_plan.poses.empty()) {
    throw nav2_core::InvalidPath("Received an empty transformed plan");
  }

  geometry_msgs::msg::TwistStamped cmd;
  cmd.header.frame_id = pose.header.frame_id;
  cmd.header.stamp = clock_->now();

  // ---------------------------------------------------------------------
  // TODO(you): turn `pose` + `transformed_global_plan` into a velocity.
  //   * transformed_global_plan.poses are in the same frame as `pose`
  //   * costmap_ros_->getCostmap() gives the local costmap for collision checks
  //   * clamp to speed_limit_ and max_angular_vel_
  // Until then the robot stays still and Nav2's progress checker aborts.
  // ---------------------------------------------------------------------
  cmd.twist.linear.x = 0.0;
  cmd.twist.angular.z = 0.0;
  return cmd;
}

void StudentController::setSpeedLimit(const double & speed_limit, const bool & percentage)
{
  if (speed_limit <= 0.0) {
    speed_limit_ = max_linear_vel_;   // "no limit"
  } else if (percentage) {
    speed_limit_ = max_linear_vel_ * std::clamp(speed_limit, 0.0, 100.0) / 100.0;
  } else {
    speed_limit_ = std::min(speed_limit, max_linear_vel_);
  }
}

}  // namespace nav_bench_controller

PLUGINLIB_EXPORT_CLASS(nav_bench_controller::StudentController, nav2_core::Controller)
