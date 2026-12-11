#include "rover_slope_layer/slope_layer.hpp"

#include <chrono>
#include <algorithm>
#include <cmath>
#include <functional>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2/exceptions.hpp"

namespace rover_slope_layer
{

namespace
{

struct RigidTransform3D
{
  double r00, r01, r02;
  double r10, r11, r12;
  double r20, r21, r22;
  double tx, ty, tz;

  static RigidTransform3D fromMsg(const geometry_msgs::msg::Transform & tf)
  {
    double x = tf.rotation.x;
    double y = tf.rotation.y;
    double z = tf.rotation.z;
    double w = tf.rotation.w;
    const double norm = std::sqrt(x * x + y * y + z * z + w * w);
    if (norm > 1e-12) {
      x /= norm;
      y /= norm;
      z /= norm;
      w /= norm;
    }

    RigidTransform3D out{};
    out.r00 = 1.0 - 2.0 * (y * y + z * z);
    out.r01 = 2.0 * (x * y - w * z);
    out.r02 = 2.0 * (x * z + w * y);

    out.r10 = 2.0 * (x * y + w * z);
    out.r11 = 1.0 - 2.0 * (x * x + z * z);
    out.r12 = 2.0 * (y * z - w * x);

    out.r20 = 2.0 * (x * z - w * y);
    out.r21 = 2.0 * (y * z + w * x);
    out.r22 = 1.0 - 2.0 * (x * x + y * y);

    out.tx = tf.translation.x;
    out.ty = tf.translation.y;
    out.tz = tf.translation.z;
    return out;
  }

  void apply(double ix, double iy, double iz, double & ox, double & oy, double & oz) const
  {
    ox = r00 * ix + r01 * iy + r02 * iz + tx;
    oy = r10 * ix + r11 * iy + r12 * iz + ty;
    oz = r20 * ix + r21 * iy + r22 * iz + tz;
  }
};

}  // namespace

SlopeLayer::SlopeLayer() = default;

void SlopeLayer::onInitialize()
{
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error("SlopeLayer: failed to lock parent LifecycleNode");
  }

  SlopeGridConfig cfg;

  enabled_ = node->declare_or_get_parameter(name_ + ".enabled", true);
  pointcloud_topic_ =
    node->declare_or_get_parameter(name_ + ".pointcloud_topic", std::string("/points"));
  cfg.max_safe_slope_deg =
    node->declare_or_get_parameter(name_ + ".max_safe_slope_deg", cfg.max_safe_slope_deg);
  cfg.max_traversable_slope_deg = node->declare_or_get_parameter(
    name_ + ".max_traversable_slope_deg", cfg.max_traversable_slope_deg);
  cfg.max_step_height =
    node->declare_or_get_parameter(name_ + ".max_step_height", cfg.max_step_height);
  cfg.fit_radius = node->declare_or_get_parameter(name_ + ".fit_radius", cfg.fit_radius);
  cfg.min_fit_cells = node->declare_or_get_parameter(name_ + ".min_fit_cells", cfg.min_fit_cells);
  const int max_cost_int = node->declare_or_get_parameter(
    name_ + ".max_traversable_cost", static_cast<int>(cfg.max_traversable_cost));
  cfg.ema_alpha = node->declare_or_get_parameter(name_ + ".ema_alpha", cfg.ema_alpha);
  cfg.observation_persistence = node->declare_or_get_parameter(
    name_ + ".observation_persistence", cfg.observation_persistence);
  min_range_ = node->declare_or_get_parameter(name_ + ".min_range", min_range_);
  max_range_ = node->declare_or_get_parameter(name_ + ".max_range", max_range_);
  transform_tolerance_ =
    node->declare_or_get_parameter(name_ + ".transform_tolerance", transform_tolerance_);

  cfg.max_traversable_cost = static_cast<uint8_t>(std::clamp(max_cost_int, 1, 252));
  grid_.setConfig(cfg);

  global_frame_ = layered_costmap_->getGlobalFrameID();
  matchSize();

  cloud_sub_ = node->create_subscription<sensor_msgs::msg::PointCloud2>(
    pointcloud_topic_,
    std::bind(&SlopeLayer::pointCloudCallback, this, std::placeholders::_1),
    nav2::qos::SensorDataQoS());

  current_ = true;

  RCLCPP_INFO(
    logger_,
    "SlopeLayer '%s' initialized on topic '%s' (frame: %s, safe<=%.1f deg, lethal>=%.1f deg, "
    "step>=%.2f m, fit_radius=%.2f m)",
    name_.c_str(), pointcloud_topic_.c_str(), global_frame_.c_str(),
    cfg.max_safe_slope_deg, cfg.max_traversable_slope_deg,
    cfg.max_step_height, cfg.fit_radius);
}

void SlopeLayer::matchSize()
{
  std::lock_guard<std::mutex> lock(grid_mutex_);
  auto * master = layered_costmap_->getCostmap();
  grid_.resize(
    master->getSizeInCellsX(),
    master->getSizeInCellsY(),
    master->getResolution(),
    master->getOriginX(),
    master->getOriginY());
  need_full_update_ = true;
}

void SlopeLayer::reset()
{
  std::lock_guard<std::mutex> lock(grid_mutex_);
  grid_.clear();
  has_dirty_bounds_ = false;
  need_full_update_ = true;
  current_ = true;
}

void SlopeLayer::pointCloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr & msg)
{
  if (!enabled_ || !tf_) {
    return;
  }

  geometry_msgs::msg::TransformStamped tf_stamped;
  try {
    tf_stamped = tf_->lookupTransform(
      global_frame_,
      msg->header.frame_id,
      rclcpp::Time(msg->header.stamp),
      rclcpp::Duration::from_seconds(transform_tolerance_));
  } catch (const tf2::TransformException & ex) {
    RCLCPP_WARN_THROTTLE(
      logger_, *clock_, 2000,
      "SlopeLayer '%s': TF lookup %s -> %s failed: %s",
      name_.c_str(), msg->header.frame_id.c_str(), global_frame_.c_str(), ex.what());
    return;
  }

  const RigidTransform3D transform = RigidTransform3D::fromMsg(tf_stamped.transform);
  const double stamp = rclcpp::Time(msg->header.stamp).seconds();
  const double min_range_sq = min_range_ * min_range_;
  const double max_range_sq = max_range_ * max_range_;

  sensor_msgs::PointCloud2ConstIterator<float> iter_x(*msg, "x");
  sensor_msgs::PointCloud2ConstIterator<float> iter_y(*msg, "y");
  sensor_msgs::PointCloud2ConstIterator<float> iter_z(*msg, "z");

  std::lock_guard<std::mutex> lock(grid_mutex_);

  for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z) {
    const double px = static_cast<double>(*iter_x);
    const double py = static_cast<double>(*iter_y);
    const double pz = static_cast<double>(*iter_z);

    if (!std::isfinite(px) || !std::isfinite(py) || !std::isfinite(pz)) {
      continue;
    }

    const double range_sq = px * px + py * py + pz * pz;
    if (range_sq < min_range_sq || range_sq > max_range_sq) {
      continue;
    }

    double wx = 0.0;
    double wy = 0.0;
    double wz = 0.0;
    transform.apply(px, py, pz, wx, wy, wz);

    if (grid_.addPoint(wx, wy, wz, stamp)) {
      dirty_min_x_ = std::min(dirty_min_x_, wx);
      dirty_min_y_ = std::min(dirty_min_y_, wy);
      dirty_max_x_ = std::max(dirty_max_x_, wx);
      dirty_max_y_ = std::max(dirty_max_y_, wy);
      has_dirty_bounds_ = true;
    }
  }

  last_cloud_stamp_ = std::max(last_cloud_stamp_, stamp);
}

void SlopeLayer::updateBounds(
  double /*robot_x*/, double /*robot_y*/, double /*robot_yaw*/,
  double * min_x, double * min_y, double * max_x, double * max_y)
{
  if (!enabled_) {
    return;
  }

  std::lock_guard<std::mutex> lock(grid_mutex_);
  auto * master = layered_costmap_->getCostmap();

  // Keep ElevationSlopeGrid synchronized with master_grid size and rolling-window origin
  if (grid_.sizeX() != master->getSizeInCellsX() ||
    grid_.sizeY() != master->getSizeInCellsY() ||
    std::abs(grid_.resolution() - master->getResolution()) > 1e-6)
  {
    grid_.resize(
      master->getSizeInCellsX(),
      master->getSizeInCellsY(),
      master->getResolution(),
      master->getOriginX(),
      master->getOriginY());
    need_full_update_ = true;
  } else if (std::abs(grid_.originX() - master->getOriginX()) >= 0.5 * master->getResolution() ||
    std::abs(grid_.originY() - master->getOriginY()) >= 0.5 * master->getResolution())
  {
    grid_.updateOrigin(master->getOriginX(), master->getOriginY());
    need_full_update_ = true;
  }

  if (need_full_update_ || grid_.config().observation_persistence > 0.0) {
    const double ox = master->getOriginX();
    const double oy = master->getOriginY();
    *min_x = std::min(*min_x, ox);
    *min_y = std::min(*min_y, oy);
    *max_x = std::max(*max_x, ox + master->getSizeInMetersX());
    *max_y = std::max(*max_y, oy + master->getSizeInMetersY());
    need_full_update_ = false;
  } else if (has_dirty_bounds_) {
    // Pad by fit_radius + 1 cell since plane fits depend on neighboring cells
    const double pad = grid_.config().fit_radius + master->getResolution();
    *min_x = std::min(*min_x, dirty_min_x_ - pad);
    *min_y = std::min(*min_y, dirty_min_y_ - pad);
    *max_x = std::max(*max_x, dirty_max_x_ + pad);
    *max_y = std::max(*max_y, dirty_max_y_ + pad);
  }

  has_dirty_bounds_ = false;
  dirty_min_x_ = std::numeric_limits<double>::max();
  dirty_min_y_ = std::numeric_limits<double>::max();
  dirty_max_x_ = std::numeric_limits<double>::lowest();
  dirty_max_y_ = std::numeric_limits<double>::lowest();
}

void SlopeLayer::updateCosts(
  nav2_costmap_2d::Costmap2D & master_grid,
  int min_i, int min_j, int max_i, int max_j)
{
  if (!enabled_) {
    return;
  }
  const auto t_start = std::chrono::steady_clock::now();

  std::lock_guard<std::mutex> lock(grid_mutex_);

  const int x_start = std::max(0, min_i);
  const int y_start = std::max(0, min_j);
  const int x_end = std::min(static_cast<int>(master_grid.getSizeInCellsX()), max_i);
  const int y_end = std::min(static_cast<int>(master_grid.getSizeInCellsY()), max_j);

  const double now_sec = (last_cloud_stamp_ > 0.0) ? last_cloud_stamp_ : clock_->now().seconds();

  for (int j = y_start; j < y_end; ++j) {
    const auto my = static_cast<unsigned int>(j);
    for (int i = x_start; i < x_end; ++i) {
      const auto mx = static_cast<unsigned int>(i);
      const uint8_t cost = grid_.computeCost(mx, my, now_sec);
      if (cost == kNoInformation) {
        continue;
      }

      const uint8_t current = master_grid.getCost(mx, my);
      if (current == nav2_costmap_2d::NO_INFORMATION || cost > current) {
        master_grid.setCost(mx, my, cost);
      }
    }
  }
  const double elapsed_ms =
  std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_start).count();
  ++cost_update_count_;
  cost_update_total_ms_ += elapsed_ms;
  cost_update_max_ms_ = std::max(cost_update_max_ms_, elapsed_ms);

  RCLCPP_INFO_THROTTLE(
    logger_, *clock_, 5000,
    "SlopeLayer '%s' (%s) updateCosts: avg=%.2f ms, max=%.2f ms (%lu updates)",
    name_.c_str(), global_frame_.c_str(),
    cost_update_total_ms_ / static_cast<double>(cost_update_count_),
    cost_update_max_ms_,
    static_cast<unsigned long>(cost_update_count_));
}

}  // namespace rover_slope_layer

PLUGINLIB_EXPORT_CLASS(rover_slope_layer::SlopeLayer, nav2_costmap_2d::Layer)