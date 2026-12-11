// Arc Pursuit: the maths, with no ROS types, so every piece can be unit-tested.
//
// Each control cycle (see arc_pursuit_controller.cpp):
//   1. pick a "carrot" on the path, a lookahead distance L ahead of the robot;
//   2. pure pursuit gives the curvature kappa* of the circular arc through the carrot;
//   3. roll out a fan of arcs around kappa* (and a few slower speeds) over a short horizon
//      and score each against the local costmap; arcs that hit an obstacle are discarded;
//   4. pick the cheapest safe arc: close to kappa*, away from obstacles, as fast as allowed;
//   5. regulate speed (tight turns, near obstacles, near the goal) and rate-limit the command.
// If no arc is safe the robot stops, and only after a patience timeout does the controller
// report failure (so a person crossing in front does not immediately trigger recoveries).
#ifndef NAV_BENCH_CONTROLLER__ARC_PURSUIT_CORE_HPP_
#define NAV_BENCH_CONTROLLER__ARC_PURSUIT_CORE_HPP_

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <vector>

namespace nav_bench_controller
{
namespace arc
{

// Costmap values (same as nav2_costmap_2d/cost_values.hpp)
constexpr std::uint8_t kFree = 0;
constexpr std::uint8_t kInscribed = 253;   // robot centre here => footprint touches an obstacle
constexpr std::uint8_t kLethal = 254;      // an obstacle cell
constexpr std::uint8_t kUnknown = 255;

struct Point
{
  double x{0.0};
  double y{0.0};
};

struct Pose2D
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

inline double normalizeAngle(double a)
{
  return std::atan2(std::sin(a), std::cos(a));
}

/// World point -> robot frame (x forward, y left).
inline Point toRobotFrame(const Pose2D & robot, const Point & p)
{
  const double dx = p.x - robot.x;
  const double dy = p.y - robot.y;
  const double c = std::cos(robot.yaw);
  const double s = std::sin(robot.yaw);
  return {c * dx + s * dy, -s * dx + c * dy};
}

inline double dist(const Point & a, const Point & b)
{
  return std::hypot(a.x - b.x, a.y - b.y);
}

/// Point on the path at distance L from the robot, searching forward from the path point
/// closest to the robot and interpolating on the segment that crosses the circle of radius L.
/// Returns the last path point if the whole remaining path is within L.
inline Point findCarrot(const std::vector<Point> & path, const Pose2D & robot, double L)
{
  const Point r{robot.x, robot.y};
  if (path.empty()) {
    return r;
  }
  std::size_t closest = 0;
  double best = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < path.size(); ++i) {
    const double d = dist(path[i], r);
    if (d < best) {
      best = d;
      closest = i;
    }
  }
  for (std::size_t i = closest; i < path.size(); ++i) {
    if (dist(path[i], r) < L) {
      continue;
    }
    if (i == closest) {
      return path[i];   // even the closest point is beyond L
    }
    // segment a->b crosses the circle |p - r| = L: solve |a + t(b - a) - r| = L for t in [0, 1]
    const Point & a = path[i - 1];
    const Point & b = path[i];
    const double dx = b.x - a.x;
    const double dy = b.y - a.y;
    const double fx = a.x - r.x;
    const double fy = a.y - r.y;
    const double qa = dx * dx + dy * dy;
    const double qb = 2.0 * (fx * dx + fy * dy);
    const double qc = fx * fx + fy * fy - L * L;
    const double disc = qb * qb - 4.0 * qa * qc;
    if (qa < 1e-12 || disc < 0.0) {
      return b;
    }
    const double t = std::clamp((-qb + std::sqrt(disc)) / (2.0 * qa), 0.0, 1.0);
    return {a.x + t * dx, a.y + t * dy};
  }
  return path.back();
}

/// Pure pursuit: curvature of the circle through the robot (tangent to its heading) and the
/// carrot, given in the robot frame. Positive = turn left.
inline double pursuitCurvature(const Point & carrot_in_robot)
{
  const double d2 = carrot_in_robot.x * carrot_in_robot.x + carrot_in_robot.y * carrot_in_robot.y;
  if (d2 < 1e-9) {
    return 0.0;
  }
  return 2.0 * carrot_in_robot.y / d2;
}

/// Pose after driving arc length s along a circle of curvature kappa (exact unicycle integration).
inline Pose2D poseOnArc(const Pose2D & start, double kappa, double s)
{
  if (std::abs(kappa) < 1e-6) {
    return {start.x + s * std::cos(start.yaw), start.y + s * std::sin(start.yaw), start.yaw};
  }
  const double yaw = start.yaw + kappa * s;
  return {
    start.x + (std::sin(yaw) - std::sin(start.yaw)) / kappa,
    start.y - (std::cos(yaw) - std::cos(start.yaw)) / kappa,
    normalizeAngle(yaw)};
}

struct ArcCheck
{
  bool collision{false};
  double free_length{0.0};        // arc length driven before the first collision sample
  std::uint8_t max_cost{0};       // highest cost along the (collision-free part of the) arc
  std::uint8_t max_cost_near{0};  // highest cost within the first `near_length` metres
};

/// Sample the costmap along an arc. `cost(x, y)` returns a costmap value (0..255).
/// A sample collides when its cost is >= kInscribed (unknown cells count as free). If the
/// robot already starts inside the inscribed zone (e.g. someone walked up to it), only truly
/// lethal cells count, so the robot is still allowed to drive out.
template<class CostFn>
ArcCheck checkArc(
  const Pose2D & start, double kappa, double length, double step, double near_length,
  CostFn && cost)
{
  ArcCheck out;
  auto effective = [&](double x, double y) -> std::uint8_t {
      const std::uint8_t c = cost(x, y);
      return c == kUnknown ? kFree : c;
    };
  const std::uint8_t start_cost = effective(start.x, start.y);
  const std::uint8_t limit = start_cost >= kInscribed ? kLethal : kInscribed;
  step = std::max(step, 1e-3);
  const int n = std::max(1, static_cast<int>(std::ceil(length / step)));
  for (int i = 1; i <= n; ++i) {
    const double s = std::min(length, i * step);
    const Pose2D p = poseOnArc(start, kappa, s);
    const std::uint8_t c = effective(p.x, p.y);
    if (c >= limit) {
      out.collision = true;
      return out;
    }
    out.free_length = s;
    out.max_cost = std::max(out.max_cost, c);
    if (s <= near_length) {
      out.max_cost_near = std::max(out.max_cost_near, c);
    }
  }
  return out;
}

struct SelectParams
{
  std::vector<double> kappa_offsets{0.0, 0.25, -0.25, 0.5, -0.5, 0.8, -0.8, 1.2, -1.2,
    1.8, -1.8, 2.6, -2.6};
  std::vector<double> speed_fractions{1.0, 0.6, 0.3};
  double horizon_time{1.6};     // s of driving to check ahead
  double min_check_length{0.4};  // m, checked even when driving slowly
  double step{0.05};            // m between costmap samples
  double near_length{0.5};      // m, "near" zone used for proximity slow-down
  double max_angular_vel{1.9};
  double w_deviation{1.0};      // per 1/m of curvature away from pure pursuit
  double w_cost{0.6};           // for max cost along the arc (normalised to 0..1)
  double w_slow{0.3};           // for giving up speed
};

struct Choice
{
  double kappa{0.0};
  double v{0.0};
  double score{0.0};
  ArcCheck check;
};

/// Evaluate the fan of arcs around kappa_ref at speeds v_ref * fraction and return the
/// cheapest collision-free one, or nothing if every arc collides.
template<class CostFn>
std::optional<Choice> selectArc(
  const Pose2D & robot, double kappa_ref, double v_ref, const SelectParams & p, CostFn && cost)
{
  std::optional<Choice> best;
  for (double f : p.speed_fractions) {
    const double v = std::max(v_ref * f, 1e-3);
    const double k_max = p.max_angular_vel / v;
    for (double off : p.kappa_offsets) {
      const double k = std::clamp(kappa_ref + off, -k_max, k_max);
      const double length = std::max(v * p.horizon_time, p.min_check_length);
      const ArcCheck c = checkArc(robot, k, length, p.step, p.near_length, cost);
      if (c.collision) {
        continue;
      }
      const double score = p.w_deviation * std::abs(k - kappa_ref) +
        p.w_cost * (std::min<int>(c.max_cost, 252) / 252.0) + p.w_slow * (1.0 - f);
      if (!best || score < best->score) {
        best = Choice{k, v_ref * f, score, c};
      }
    }
  }
  return best;
}

/// Target speed before obstacle checks: full speed, slower in tight turns (radius below
/// min_radius) and when approaching the goal.
inline double regulateSpeed(
  double v_max, double kappa, double dist_to_goal, double min_radius, double min_turn_speed,
  double approach_dist, double min_approach_speed)
{
  double v = v_max;
  const double ak = std::abs(kappa);
  if (ak > 1e-6 && 1.0 / ak < min_radius) {
    v = std::max(v_max * (1.0 / ak) / min_radius, std::min(min_turn_speed, v_max));
  }
  if (dist_to_goal < approach_dist) {
    v = std::min(v, std::max(v_max * dist_to_goal / approach_dist, min_approach_speed));
  }
  return std::min(v, v_max);
}

/// Slow down near obstacles: 1.0 in free space, min_factor when the arc grazes the
/// inscribed zone (cost 252).
inline double proximityFactor(std::uint8_t near_cost, double min_factor)
{
  const double c = std::min<int>(near_cost, 252) / 252.0;
  return std::max(min_factor, 1.0 - (1.0 - min_factor) * c);
}

/// Rate limit with separate rates for speeding up and slowing down (braking is faster).
inline double rateLimit(double target, double current, double up_rate, double down_rate, double dt)
{
  const bool speeding_up = target * current >= 0.0 && std::abs(target) > std::abs(current);
  const double max_step = (speeding_up ? up_rate : down_rate) * dt;
  return current + std::clamp(target - current, -max_step, max_step);
}

/// Turn-in-place command: proportional, with a floor so it does not stall short of the target.
inline double rotateCommand(double angle_error, double gain, double min_w, double max_w)
{
  if (std::abs(angle_error) < 1e-3) {
    return 0.0;
  }
  const double w = std::clamp(std::abs(gain * angle_error), min_w, max_w);
  return angle_error > 0.0 ? w : -w;
}

}  // namespace arc
}  // namespace nav_bench_controller

#endif  // NAV_BENCH_CONTROLLER__ARC_PURSUIT_CORE_HPP_
