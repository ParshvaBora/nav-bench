#include "nav_bench_controller/arc_pursuit_controller.hpp"

#include <algorithm>
#include <cmath>
#include <mutex>
#include <vector>

#include "nav2_core/controller_exceptions.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "nav2_ros_common/node_utils.hpp"
#include "nav2_util/robot_utils.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace nav_bench_controller
{

namespace
{
double yawOf(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}
}  // namespace

void ArcPursuitController::configure(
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

  auto param = [&](const std::string & key, auto def) {
      return node->declare_or_get_parameter(plugin_name_ + "." + key, def);
    };
  max_linear_vel_ = param("max_linear_vel", 0.45);
  max_angular_vel_ = param("max_angular_vel", 1.9);
  linear_accel_ = param("linear_accel", 1.0);
  linear_decel_ = param("linear_decel", 2.5);
  angular_accel_ = param("angular_accel", 2.0);
  lookahead_time_ = param("lookahead_time", 1.5);
  min_lookahead_ = param("min_lookahead", 0.35);
  max_lookahead_ = param("max_lookahead", 0.9);
  rotate_to_path_angle_ = param("rotate_to_path_angle", 0.785);
  rotate_gain_ = param("rotate_gain", 1.5);
  min_rotate_vel_ = param("min_rotate_vel", 0.3);
  min_turn_radius_ = param("min_turn_radius", 0.9);
  min_turn_speed_ = param("min_turn_speed", 0.18);
  approach_dist_ = param("approach_dist", 0.6);
  min_approach_speed_ = param("min_approach_speed", 0.08);
  proximity_min_factor_ = param("proximity_min_factor", 0.4);
  blocked_patience_ = param("blocked_patience", 2.5);
  select_.kappa_offsets = param("kappa_offsets", select_.kappa_offsets);
  select_.speed_fractions = param("speed_fractions", select_.speed_fractions);
  select_.horizon_time = param("horizon_time", select_.horizon_time);
  select_.min_check_length = param("min_check_length", select_.min_check_length);
  select_.near_length = param("near_length", select_.near_length);
  select_.w_deviation = param("w_deviation", select_.w_deviation);
  select_.w_cost = param("w_cost", select_.w_cost);
  select_.w_slow = param("w_slow", select_.w_slow);
  select_.step = costmap_ros_->getCostmap()->getResolution();
  select_.max_angular_vel = max_angular_vel_;
  speed_limit_ = max_linear_vel_;

  RCLCPP_INFO(
    logger_, "ArcPursuit '%s' configured: v_max %.2f m/s, w_max %.2f rad/s, %zu arcs x %zu speeds",
    plugin_name_.c_str(), max_linear_vel_, max_angular_vel_, select_.kappa_offsets.size(),
    select_.speed_fractions.size());
}

void ArcPursuitController::cleanup() {resetState();}
void ArcPursuitController::activate() {resetState();}
void ArcPursuitController::deactivate() {resetState();}

void ArcPursuitController::newPathReceived(const nav_msgs::msg::Path & /*raw_global_path*/)
{
  blocked_since_.reset();
}

void ArcPursuitController::resetState()
{
  last_v_ = 0.0;
  last_w_ = 0.0;
  last_time_.reset();
  blocked_since_.reset();
  rotating_to_path_ = false;
}

double ArcPursuitController::goalYaw(
  const geometry_msgs::msg::PoseStamped & global_goal, const nav_msgs::msg::Path & plan)
{
  const std::string & frame = plan.header.frame_id;
  if (global_goal.header.frame_id.empty() || global_goal.header.frame_id == frame) {
    return yawOf(global_goal.pose.orientation);
  }
  geometry_msgs::msg::PoseStamped out;
  if (nav2_util::transformPoseInTargetFrame(global_goal, out, *tf_, frame, 0.1)) {
    return yawOf(out.pose.orientation);
  }
  return yawOf(plan.poses.back().pose.orientation);
}

geometry_msgs::msg::TwistStamped ArcPursuitController::makeCommand(
  const geometry_msgs::msg::PoseStamped & pose, double v, double w, double dt)
{
  // braking is allowed to be quicker than speeding up; turning rate is limited both ways
  last_v_ = arc::rateLimit(v, last_v_, linear_accel_, linear_decel_, dt);
  last_w_ = std::clamp(
    arc::rateLimit(w, last_w_, angular_accel_, angular_accel_, dt), -max_angular_vel_,
    max_angular_vel_);
  geometry_msgs::msg::TwistStamped cmd;
  cmd.header.frame_id = pose.header.frame_id;
  cmd.header.stamp = clock_->now();
  cmd.twist.linear.x = last_v_;
  cmd.twist.angular.z = last_w_;
  return cmd;
}

geometry_msgs::msg::TwistStamped ArcPursuitController::computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped & pose,
  const geometry_msgs::msg::Twist & velocity,
  nav2_core::GoalChecker * goal_checker,
  const nav_msgs::msg::Path & transformed_global_plan,
  const geometry_msgs::msg::PoseStamped & global_goal)
{
  const auto & plan = transformed_global_plan;
  if (plan.poses.empty()) {
    throw nav2_core::InvalidPath("Received an empty transformed plan");
  }
  if (!warned_frames_ && plan.header.frame_id != costmap_ros_->getGlobalFrameID()) {
    RCLCPP_WARN(
      logger_, "plan frame '%s' differs from costmap frame '%s'", plan.header.frame_id.c_str(),
      costmap_ros_->getGlobalFrameID().c_str());
    warned_frames_ = true;
  }

  // time step; after a pause (new goal, recovery) start from the measured velocity
  const rclcpp::Time now = clock_->now();
  double dt = 0.05;
  if (last_time_ && (now - *last_time_).seconds() > 0.0 && (now - *last_time_).seconds() < 0.5) {
    dt = (now - *last_time_).seconds();
  } else {
    last_v_ = velocity.linear.x;
    last_w_ = velocity.angular.z;
  }
  last_time_ = now;

  const arc::Pose2D robot{pose.pose.position.x, pose.pose.position.y,
    yawOf(pose.pose.orientation)};
  std::vector<arc::Point> path;
  path.reserve(plan.poses.size());
  for (const auto & p : plan.poses) {
    path.push_back({p.pose.position.x, p.pose.position.y});
  }
  const arc::Point goal = path.back();
  const double dist_to_goal = arc::dist(goal, {robot.x, robot.y});

  // 1) at the goal position: turn on the spot to the goal heading
  geometry_msgs::msg::PoseStamped goal_pose = plan.poses.back();
  const double goal_yaw = goalYaw(global_goal, plan);
  goal_pose.pose.orientation.z = std::sin(goal_yaw / 2.0);
  goal_pose.pose.orientation.w = std::cos(goal_yaw / 2.0);
  goal_pose.pose.orientation.x = goal_pose.pose.orientation.y = 0.0;
  const bool xy_reached = goal_checker ?
    goal_checker->isGoalXYReached(pose.pose, goal_pose.pose, velocity, plan) :
    dist_to_goal < 0.25;
  if (xy_reached) {
    const double err = arc::normalizeAngle(goal_yaw - robot.yaw);
    blocked_since_.reset();
    return makeCommand(
      pose, 0.0, arc::rotateCommand(err, rotate_gain_, min_rotate_vel_, max_angular_vel_), dt);
  }

  // 2) carrot and pure pursuit curvature
  const double lookahead = std::clamp(
    std::abs(last_v_) * lookahead_time_, min_lookahead_, max_lookahead_);
  const arc::Point carrot = arc::toRobotFrame(robot, arc::findCarrot(path, robot, lookahead));
  const double angle_to_carrot = std::atan2(carrot.y, carrot.x);

  // 3) facing the wrong way: turn on the spot first (with hysteresis)
  if (std::abs(angle_to_carrot) > rotate_to_path_angle_) {
    rotating_to_path_ = true;
  } else if (std::abs(angle_to_carrot) < 0.5 * rotate_to_path_angle_) {
    rotating_to_path_ = false;
  }
  if (rotating_to_path_) {
    blocked_since_.reset();
    return makeCommand(
      pose, 0.0,
      arc::rotateCommand(angle_to_carrot, rotate_gain_, min_rotate_vel_, max_angular_vel_), dt);
  }

  const double kappa_ref = arc::pursuitCurvature(carrot);
  const double v_ref = arc::regulateSpeed(
    speed_limit_, kappa_ref, dist_to_goal, min_turn_radius_, min_turn_speed_, approach_dist_,
    min_approach_speed_);

  // 4) choose the best collision-free arc against the local costmap
  std::optional<arc::Choice> choice;
  {
    nav2_costmap_2d::Costmap2D * costmap = costmap_ros_->getCostmap();
    std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*(costmap->getMutex()));
    auto cost = [costmap](double x, double y) -> std::uint8_t {
        unsigned int mx = 0, my = 0;
        if (!costmap->worldToMap(x, y, mx, my)) {
          return arc::kUnknown;
        }
        return costmap->getCost(mx, my);
      };
    choice = arc::selectArc(robot, kappa_ref, v_ref, select_, cost);
  }

  if (!choice) {
    // everything ahead is blocked: stop and wait a little (people move), then give up and
    // let Nav2's recovery behaviours (clear costmap, back up, replan) take over
    if (!blocked_since_) {
      blocked_since_ = now;
    }
    const double waited = (now - *blocked_since_).seconds();
    if (waited > blocked_patience_) {
      blocked_since_.reset();
      throw nav2_core::NoValidControl("ArcPursuit: every arc ahead is blocked");
    }
    RCLCPP_WARN_THROTTLE(
      logger_, *clock_, 2000, "ArcPursuit: blocked, waiting (%.1f / %.1f s)", waited,
      blocked_patience_);
    return makeCommand(pose, 0.0, 0.0, dt);
  }
  blocked_since_.reset();

  // 5) slow down near obstacles, keep the chosen curvature while speed ramps
  const double v = choice->v * arc::proximityFactor(choice->check.max_cost_near,
      proximity_min_factor_);
  const double v_cmd = arc::rateLimit(v, last_v_, linear_accel_, linear_decel_, dt);
  return makeCommand(pose, v_cmd, v_cmd * choice->kappa, dt);
}

void ArcPursuitController::setSpeedLimit(const double & speed_limit, const bool & percentage)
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

PLUGINLIB_EXPORT_CLASS(nav_bench_controller::ArcPursuitController, nav2_core::Controller)
