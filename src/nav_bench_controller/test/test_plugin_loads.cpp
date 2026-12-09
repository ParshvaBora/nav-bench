#include <gtest/gtest.h>

#include <memory>

#include "nav2_core/controller.hpp"
#include "pluginlib/class_loader.hpp"

TEST(StudentController, LoadsThroughPluginlib)
{
  pluginlib::ClassLoader<nav2_core::Controller> loader("nav2_core", "nav2_core::Controller");
  auto ctrl = loader.createSharedInstance("nav_bench_controller::StudentController");
  ASSERT_NE(ctrl, nullptr);
}
