#pragma once
#include <mutex>
#include <vector>
#include <geometry_msgs/msg/pose_array.hpp>
#include <nav2_costmap_2d/layer.hpp>

namespace minimal_shared_obstacle_layer
{
struct CellBox {double x, y, half;};
// Public pure raster helper also used by offline integration tests.
void markCells(nav2_costmap_2d::Costmap2D & master,
  const std::vector<CellBox> & cells, int min_i, int min_j, int max_i, int max_j);

class SharedObstacleLayer : public nav2_costmap_2d::Layer
{
public:
  void onInitialize() override;
  void updateBounds(double, double, double, double *, double *, double *, double *) override;
  void updateCosts(nav2_costmap_2d::Costmap2D &, int, int, int, int) override;
  // Do not clear persistent shared observations via Nav2 clear-costmap recovery.
  void reset() override {current_ = false;}
  bool isClearable() override {return false;}
protected:
  std::mutex snapshot_mutex_;
  geometry_msgs::msg::PoseArray::ConstSharedPtr snapshot_;
  rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr subscription_;
  std::vector<CellBox> projected_;
  double source_resolution_{0.05};
};
}  // namespace minimal_shared_obstacle_layer
