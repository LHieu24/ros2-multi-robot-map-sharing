#include <gtest/gtest.h>
#include <memory>
#include <minimal_shared_obstacle_layer/shared_layer.hpp>
#include <nav2_costmap_2d/cost_values.hpp>
#include <pluginlib/class_loader.hpp>

using nav2_costmap_2d::LETHAL_OBSTACLE;
using nav2_costmap_2d::FREE_SPACE;
using minimal_shared_obstacle_layer::markCells;

TEST(SharedPlugin, LoadsByConfiguredPluginName)
{
  pluginlib::ClassLoader<nav2_costmap_2d::Layer> loader(
    "nav2_costmap_2d", "nav2_costmap_2d::Layer");
  auto instance = loader.createSharedInstance("minimal_shared_obstacle_layer::SharedObstacleLayer");
  ASSERT_NE(instance, nullptr);
}

TEST(SharedRaster, DifferentResolutionsAndWindowClipping)
{
  nav2_costmap_2d::Costmap2D grid(10, 10, 0.06, 0, 0, FREE_SPACE);
  markCells(grid, {{0.06, 0.06, 0.025}, {-100, -100, .025}, {100, 100, .025}}, 0, 0, 10, 10);
  for (unsigned int x = 0; x < 2; ++x) {
    for (unsigned int y = 0; y < 2; ++y) {EXPECT_EQ(grid.getCost(x, y), LETHAL_OBSTACLE);}
  }
  EXPECT_EQ(grid.getCost(3, 3), FREE_SPACE);
}

TEST(SharedRaster, AlignedCellDoesNotMarkTouchingNeighbors)
{
  for (double origin : {0.0, -1.319, -11.925}) {
    nav2_costmap_2d::Costmap2D grid(20, 20, .05, origin, origin, FREE_SPACE);
    markCells(grid, {{origin + 7.5 * .05, origin + 7.5 * .05, .025}}, 0, 0, 20, 20);
    for (unsigned int y = 0; y < 20; ++y) {
      for (unsigned int x = 0; x < 20; ++x) {
        EXPECT_EQ(grid.getCost(x, y), (x == 7 && y == 7) ? LETHAL_OBSTACLE : FREE_SPACE)
          << "origin=" << origin << " x=" << x << " y=" << y;
      }
    }
  }
}

class TestLayer : public minimal_shared_obstacle_layer::SharedObstacleLayer
{
public:
  void setup(nav2_costmap_2d::LayeredCostmap * parent)
  {layered_costmap_ = parent; enabled_ = true;}
  void snapshot(const std::vector<std::pair<double, double>> & cells)
  {
    auto msg = std::make_shared<geometry_msgs::msg::PoseArray>();
    msg->header.frame_id = "map";
    for (const auto & xy : cells) {
      geometry_msgs::msg::Pose p;
      p.position.x = xy.first; p.position.y = xy.second;
      msg->poses.push_back(p);
    }
    snapshot_ = msg;
  }
  void wrongFrameSnapshot()
  {
    auto msg = std::make_shared<geometry_msgs::msg::PoseArray>();
    msg->header.frame_id = "other_map";
    snapshot_ = msg;
  }
};

TEST(SharedSnapshot, RemovalRequestsWholeBoundsAndPreservesOtherLayerCosts)
{
  nav2_costmap_2d::LayeredCostmap parent("map", false, false);
  parent.resizeMap(20, 20, .05, 0, 0);
  TestLayer layer;
  layer.setup(&parent);
  auto master = parent.getCostmap();
  layer.snapshot({{.375, .375}});
  double minx=100, miny=100, maxx=-100, maxy=-100;
  layer.updateBounds(0, 0, 0, &minx, &miny, &maxx, &maxy);
  layer.updateCosts(*master, 0, 0, 20, 20);
  EXPECT_EQ(master->getCost(7, 7), LETHAL_OBSTACLE);
  layer.snapshot({});
  layer.updateBounds(0, 0, 0, &minx, &miny, &maxx, &maxy);
  EXPECT_LE(minx, 0);
  EXPECT_GT(maxx, .95);
  // LayeredCostmap resets the requested master bounds each cycle, then other
  // layers redraw. An independent static/sensor obstacle must remain lethal.
  master->resetMap(0, 0, 20, 20);
  master->setCost(1, 1, LETHAL_OBSTACLE);
  layer.updateCosts(*master, 0, 0, 20, 20);
  EXPECT_EQ(master->getCost(7, 7), FREE_SPACE);
  EXPECT_EQ(master->getCost(1, 1), LETHAL_OBSTACLE);
  EXPECT_TRUE(layer.isCurrent());
}

TEST(SharedSnapshot, LayeredCostmapActuallyClearsRemovedSnapshot)
{
  nav2_costmap_2d::LayeredCostmap parent("map", false, false);
  parent.resizeMap(20, 20, .05, 0, 0);
  auto layer = std::make_shared<TestLayer>();
  layer->setup(&parent);
  parent.addPlugin(layer);
  layer->snapshot({{.375, .375}});
  parent.updateMap(.5, .5, 0);
  EXPECT_EQ(parent.getCostmap()->getCost(7, 7), LETHAL_OBSTACLE);
  layer->snapshot({});
  parent.updateMap(.5, .5, 0);
  EXPECT_EQ(parent.getCostmap()->getCost(7, 7), FREE_SPACE);
}

TEST(SharedSnapshot, WrongFrameEmptySnapshotCannotClearExistingMarks)
{
  nav2_costmap_2d::LayeredCostmap parent("map", false, false);
  parent.resizeMap(20, 20, .05, 0, 0);
  auto layer = std::make_shared<TestLayer>();
  layer->setup(&parent);
  parent.addPlugin(layer);
  layer->snapshot({{.375, .375}});
  parent.updateMap(.5, .5, 0);
  layer->wrongFrameSnapshot();
  parent.updateMap(.5, .5, 0);
  EXPECT_EQ(parent.getCostmap()->getCost(7, 7), LETHAL_OBSTACLE);
  EXPECT_FALSE(layer->isCurrent());
}
