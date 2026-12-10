// Unit tests for the Arc Pursuit maths (no ROS needed).
#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <vector>

#include "nav_bench_controller/arc_pursuit_core.hpp"

using nav_bench_controller::arc::Point;
using nav_bench_controller::arc::Pose2D;
namespace arc = nav_bench_controller::arc;

namespace
{
std::vector<Point> straightPath(double length, double step = 0.05)
{
  std::vector<Point> p;
  for (double x = 0.0; x <= length + 1e-9; x += step) {
    p.push_back({x, 0.0});
  }
  return p;
}

// empty costmap, plus optionally a wall (lethal) at x >= wall_x with its inscribed band
// in front of it
struct Wall
{
  double wall_x{1e9};
  double inscribed{0.22};
  std::uint8_t operator()(double x, double /*y*/) const
  {
    if (x >= wall_x) {
      return arc::kLethal;
    }
    if (x >= wall_x - inscribed) {
      return arc::kInscribed;
    }
    return arc::kFree;
  }
};
}  // namespace

TEST(ArcCore, NormalizeAngle)
{
  EXPECT_NEAR(arc::normalizeAngle(3 * M_PI), M_PI, 1e-9);
  EXPECT_NEAR(arc::normalizeAngle(-M_PI / 2 - 2 * M_PI), -M_PI / 2, 1e-9);
}

TEST(ArcCore, RobotFrame)
{
  const Point p = arc::toRobotFrame({1.0, 1.0, M_PI / 2}, {1.0, 2.0});
  EXPECT_NEAR(p.x, 1.0, 1e-9);   // straight ahead of a robot facing +y
  EXPECT_NEAR(p.y, 0.0, 1e-9);
}

TEST(ArcCore, CarrotIsOnPathAtLookaheadDistance)
{
  const auto path = straightPath(3.0, 0.1);
  const Point c = arc::findCarrot(path, {0.5, 0.3, 0.0}, 0.5);
  EXPECT_NEAR(std::hypot(c.x - 0.5, c.y - 0.3), 0.5, 1e-6);
  EXPECT_NEAR(c.y, 0.0, 1e-9);
  EXPECT_GT(c.x, 0.5);   // ahead, not behind
}

TEST(ArcCore, CarrotFallsBackToPathEnd)
{
  const auto path = straightPath(0.3);
  const Point c = arc::findCarrot(path, {0.0, 0.0, 0.0}, 0.9);
  EXPECT_NEAR(c.x, path.back().x, 1e-9);
}

TEST(ArcCore, PursuitCurvature)
{
  EXPECT_NEAR(arc::pursuitCurvature({1.0, 0.0}), 0.0, 1e-12);
  // carrot at (0.5, 0.5): the circle through it, tangent to x, has radius 0.5
  EXPECT_NEAR(arc::pursuitCurvature({0.5, 0.5}), 2.0, 1e-9);
  EXPECT_LT(arc::pursuitCurvature({0.5, -0.5}), 0.0);
}

TEST(ArcCore, PoseOnArcQuarterCircle)
{
  // radius 1 left turn, quarter circle: (0,0,0) -> (1,1,pi/2)
  const Pose2D p = arc::poseOnArc({0.0, 0.0, 0.0}, 1.0, M_PI / 2);
  EXPECT_NEAR(p.x, 1.0, 1e-9);
  EXPECT_NEAR(p.y, 1.0, 1e-9);
  EXPECT_NEAR(p.yaw, M_PI / 2, 1e-9);
}

TEST(ArcCore, CheckArcFindsWall)
{
  const Wall wall{1.0};
  const auto hit = arc::checkArc({0.0, 0.0, 0.0}, 0.0, 1.0, 0.05, 0.5, wall);
  EXPECT_TRUE(hit.collision);
  const auto free = arc::checkArc({0.0, 0.0, 0.0}, 0.0, 0.5, 0.05, 0.5, wall);
  EXPECT_FALSE(free.collision);
  EXPECT_NEAR(free.free_length, 0.5, 1e-9);
  // turning away from the wall (half circle of radius 0.25 stays at x <= 0.25)
  const auto away = arc::checkArc({0.0, 0.0, 0.0}, 4.0, 0.7, 0.05, 0.5, Wall{0.6});
  EXPECT_FALSE(away.collision);
}

TEST(ArcCore, StartingInsideInscribedZoneCanStillLeave)
{
  // robot already within the inscribed band: driving away is allowed, into the wall is not
  const Wall wall{0.1};
  EXPECT_FALSE(arc::checkArc({0.0, 0.0, M_PI}, 0.0, 0.5, 0.05, 0.5, wall).collision);
  EXPECT_TRUE(arc::checkArc({0.0, 0.0, 0.0}, 0.0, 0.5, 0.05, 0.5, wall).collision);
}

TEST(ArcCore, SelectPrefersPurePursuitWhenFree)
{
  arc::SelectParams p;
  const auto c = arc::selectArc({0.0, 0.0, 0.0}, 0.3, 0.45, p, Wall{});
  ASSERT_TRUE(c.has_value());
  EXPECT_NEAR(c->kappa, 0.3, 1e-9);
  EXPECT_NEAR(c->v, 0.45, 1e-9);
}

TEST(ArcCore, SelectBendsAroundAnObstacleAhead)
{
  // a 0.4 m wide block straight ahead, 0.5 m away; open space either side
  auto block = [](double x, double y) -> std::uint8_t {
      return (x > 0.35 && x < 1.2 && std::abs(y) < 0.2 + 0.22) ? arc::kInscribed : arc::kFree;
    };
  arc::SelectParams p;
  const auto c = arc::selectArc({0.0, 0.0, 0.0}, 0.0, 0.45, p, block);
  ASSERT_TRUE(c.has_value());
  EXPECT_GT(std::abs(c->kappa), 0.4);   // had to turn
  EXPECT_FALSE(c->check.collision);
}

TEST(ArcCore, SelectReportsFullyBlocked)
{
  // wall right in front: nothing forward is safe
  auto wall = [](double x, double /*y*/) -> std::uint8_t {
      return x > 0.02 ? arc::kInscribed : arc::kFree;
    };
  arc::SelectParams p;
  EXPECT_FALSE(arc::selectArc({0.0, 0.0, 0.0}, 0.0, 0.45, p, wall).has_value());
}

TEST(ArcCore, RegulateSpeed)
{
  // straight, far from goal: full speed
  EXPECT_NEAR(arc::regulateSpeed(0.45, 0.0, 5.0, 0.9, 0.18, 0.6, 0.08), 0.45, 1e-9);
  // radius 0.45 (half of min radius 0.9): half speed
  EXPECT_NEAR(arc::regulateSpeed(0.45, 1.0 / 0.45, 5.0, 0.9, 0.18, 0.6, 0.08), 0.225, 1e-9);
  // very tight turn: floor
  EXPECT_NEAR(arc::regulateSpeed(0.45, 20.0, 5.0, 0.9, 0.18, 0.6, 0.08), 0.18, 1e-9);
  // 0.3 m from goal with 0.6 m approach distance: half speed
  EXPECT_NEAR(arc::regulateSpeed(0.45, 0.0, 0.3, 0.9, 0.18, 0.6, 0.08), 0.225, 1e-9);
  EXPECT_NEAR(arc::regulateSpeed(0.45, 0.0, 0.01, 0.9, 0.18, 0.6, 0.08), 0.08, 1e-9);
}

TEST(ArcCore, ProximityFactor)
{
  EXPECT_NEAR(arc::proximityFactor(0, 0.4), 1.0, 1e-9);
  EXPECT_NEAR(arc::proximityFactor(252, 0.4), 0.4, 1e-9);
  EXPECT_NEAR(arc::proximityFactor(126, 0.4), 0.7, 1e-9);
}

TEST(ArcCore, RateLimitBrakesFasterThanItAccelerates)
{
  EXPECT_NEAR(arc::rateLimit(0.45, 0.0, 1.0, 2.5, 0.05), 0.05, 1e-9);
  EXPECT_NEAR(arc::rateLimit(0.0, 0.45, 1.0, 2.5, 0.05), 0.325, 1e-9);
  EXPECT_NEAR(arc::rateLimit(0.1, 0.09, 1.0, 2.5, 0.05), 0.1, 1e-9);   // within the step
}

TEST(ArcCore, RotateCommand)
{
  EXPECT_NEAR(arc::rotateCommand(1.0, 1.5, 0.3, 1.9), 1.5, 1e-9);
  EXPECT_NEAR(arc::rotateCommand(-0.05, 1.5, 0.3, 1.9), -0.3, 1e-9);   // floor
  EXPECT_NEAR(arc::rotateCommand(3.0, 1.5, 0.3, 1.9), 1.9, 1e-9);      // cap
  EXPECT_EQ(arc::rotateCommand(0.0, 1.5, 0.3, 1.9), 0.0);
}
