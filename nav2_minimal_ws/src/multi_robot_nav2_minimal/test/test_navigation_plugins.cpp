#include <gtest/gtest.h>
#include <pluginlib/class_loader.hpp>
#include <nav2_core/controller.hpp>
#include <nav2_core/global_planner.hpp>
TEST(NavigationPlugins, RPPAndNavFnLoadFromInstalledPackages)
{
  pluginlib::ClassLoader<nav2_core::Controller> controllers("nav2_core", "nav2_core::Controller");
  auto controller=controllers.createSharedInstance("nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController");
  ASSERT_NE(controller, nullptr);
  pluginlib::ClassLoader<nav2_core::GlobalPlanner> planners("nav2_core", "nav2_core::GlobalPlanner");
  auto planner=planners.createSharedInstance("nav2_navfn_planner::NavfnPlanner");
  ASSERT_NE(planner, nullptr);
}
