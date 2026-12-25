#include "minimal_shared_obstacle_layer/shared_layer.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <pluginlib/class_list_macros.hpp>
#include <nav2_costmap_2d/cost_values.hpp>
#include <tf2/LinearMath/Transform.hpp>
#include <tf2/time.hpp>

namespace minimal_shared_obstacle_layer
{
void markCells(nav2_costmap_2d::Costmap2D & master,
  const std::vector<CellBox> & cells, int min_i, int min_j, int max_i, int max_j)
{
  const double res = master.getResolution();
  // Ignore roundoff at touching edges: 0.35/0.05 can be 6.999999999999999.
  constexpr double cell_epsilon = 1e-9;
  for (const auto & cell : cells) {
    // Rasterize every master cell touched by the source-cell bounding box,
    // rather than dropping source cells when grid resolutions differ.
    int left = std::max(min_i, static_cast<int>(std::floor(
      (cell.x - cell.half - master.getOriginX()) / res + cell_epsilon)));
    int bottom = std::max(min_j, static_cast<int>(std::floor(
      (cell.y - cell.half - master.getOriginY()) / res + cell_epsilon)));
    int right = std::min({max_i, static_cast<int>(master.getSizeInCellsX()),
      static_cast<int>(std::ceil((cell.x + cell.half - master.getOriginX()) / res - cell_epsilon))});
    int top = std::min({max_j, static_cast<int>(master.getSizeInCellsY()),
      static_cast<int>(std::ceil((cell.y + cell.half - master.getOriginY()) / res - cell_epsilon))});
    left = std::max(left, 0);
    bottom = std::max(bottom, 0);
    for (int y = bottom; y < top; ++y) {
      for (int x = left; x < right; ++x) {
        master.setCost(x, y, nav2_costmap_2d::LETHAL_OBSTACLE);
      }
    }
  }
}

void SharedObstacleLayer::onInitialize()
{
  auto node = node_.lock();
  if (!node) {throw std::runtime_error("Costmap node expired");}
  declareParameter("enabled", rclcpp::ParameterValue(true));
  declareParameter("topic", rclcpp::ParameterValue(std::string("/shared_obstacles")));
  declareParameter("source_resolution", rclcpp::ParameterValue(0.05));
  node->get_parameter(name_ + ".enabled", enabled_);
  node->get_parameter(name_ + ".source_resolution", source_resolution_);
  if (!std::isfinite(source_resolution_) || source_resolution_ <= 0) {
    throw std::runtime_error("Invalid shared source_resolution");
  }
  std::string topic;
  node->get_parameter(name_ + ".topic", topic);
  rclcpp::SubscriptionOptions options;
  options.callback_group = callback_group_;
  subscription_ = node->create_subscription<geometry_msgs::msg::PoseArray>(
    topic, rclcpp::QoS(1).reliable().transient_local(),
    [this](geometry_msgs::msg::PoseArray::ConstSharedPtr msg) {
      // Bridge already projects cell areas into this robot's own map. Never
      // infer a map relation from an unrelated/global TF, even for empty data.
      if (msg->header.frame_id != layered_costmap_->getGlobalFrameID()) {return;}
      for (const auto & pose : msg->poses) {
        if (!std::isfinite(pose.position.x) || !std::isfinite(pose.position.y)) {return;}
      }
      std::lock_guard<std::mutex> lock(snapshot_mutex_);
      snapshot_ = msg;  // Full replacement, including an explicitly empty snapshot.
    }, options);
  current_ = false;
}

void SharedObstacleLayer::updateBounds(
  double, double, double, double * min_x, double * min_y, double * max_x, double * max_y)
{
  if (!enabled_) {return;}
  // Rebuild the full master region so removed shared cells AND their old
  // inflation are cleared. Other layers redraw their independent observations.
  auto master = layered_costmap_->getCostmap();
  *min_x = std::min(*min_x, master->getOriginX());
  *min_y = std::min(*min_y, master->getOriginY());
  *max_x = std::max(*max_x, master->getOriginX() + master->getSizeInMetersX());
  *max_y = std::max(*max_y, master->getOriginY() + master->getSizeInMetersY());
  geometry_msgs::msg::PoseArray::ConstSharedPtr snapshot;
  {std::lock_guard<std::mutex> lock(snapshot_mutex_); snapshot = snapshot_;}
  if (!snapshot) {current_ = false; return;}
  if (snapshot->header.frame_id != layered_costmap_->getGlobalFrameID()) {
    current_ = false;
    return;
  }
  if (snapshot->poses.empty()) {projected_.clear(); current_ = true; return;}
  tf2::Transform transform;
  transform.setIdentity();
  try {
    if (snapshot->header.frame_id != layered_costmap_->getGlobalFrameID()) {
      // These are persistent map locations, not sensor observations at publish time.
      auto msg = tf_->lookupTransform(layered_costmap_->getGlobalFrameID(),
        snapshot->header.frame_id, tf2::TimePointZero);
      const auto & q = msg.transform.rotation;
      const auto & t = msg.transform.translation;
      transform = tf2::Transform(tf2::Quaternion(q.x, q.y, q.z, q.w),
        tf2::Vector3(t.x, t.y, t.z));
    }
    std::vector<CellBox> next;
    const auto & basis = transform.getBasis();
    double half = source_resolution_ * 0.5 * std::max(
      std::abs(basis[0][0]) + std::abs(basis[0][1]),
      std::abs(basis[1][0]) + std::abs(basis[1][1]));
    for (const auto & pose : snapshot->poses) {
      auto point = transform * tf2::Vector3(pose.position.x, pose.position.y, 0);
      next.push_back({point.x(), point.y(), half});
    }
    projected_ = std::move(next);
    current_ = true;
  } catch (const tf2::TransformException &) {
    // Retain old marks; do not interpret missing TF as evidence of FREE.
    current_ = false;
  }
}

void SharedObstacleLayer::updateCosts(
  nav2_costmap_2d::Costmap2D & master, int min_i, int min_j, int max_i, int max_j)
{
  if (enabled_) {markCells(master, projected_, min_i, min_j, max_i, max_j);}
}
}  // namespace minimal_shared_obstacle_layer

PLUGINLIB_EXPORT_CLASS(minimal_shared_obstacle_layer::SharedObstacleLayer, nav2_costmap_2d::Layer)
