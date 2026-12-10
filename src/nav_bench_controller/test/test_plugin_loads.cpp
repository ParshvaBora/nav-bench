#include <gtest/gtest.h>

#include <memory>

#include "nav2_core/controller.hpp"
#include "pluginlib/class_loader.hpp"

TEST(ArcPursuitController, LoadsThroughPluginlib)
{
  pluginlib::ClassLoader<nav2_core::Controller> loader("nav2_core", "nav2_core::Controller");
  auto ctrl = loader.createSharedInstance("nav_bench_controller::ArcPursuitController");
  ASSERT_NE(ctrl, nullptr);
}
