#include "rover_slope_layer/elevation_slope_grid.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace rover_slope_layer
{

namespace
{
constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;
constexpr double kDetEpsilon = 1e-6;
constexpr double kTraceEpsilon = 1e-4;
}  // namespace

ElevationSlopeGrid::ElevationSlopeGrid(const SlopeGridConfig & config)
: config_(config)
{
}

void ElevationSlopeGrid::setConfig(const SlopeGridConfig & config)
{
  config_ = config;
}

void ElevationSlopeGrid::resize(
  unsigned int size_x, unsigned int size_y, double resolution,
  double origin_x, double origin_y)
{
  size_x_ = size_x;
  size_y_ = size_y;
  resolution_ = resolution;
  origin_x_ = origin_x;
  origin_y_ = origin_y;
  cells_.assign(static_cast<std::size_t>(size_x_) * size_y_, ElevationCell{});
}

void ElevationSlopeGrid::updateOrigin(double new_origin_x, double new_origin_y)
{
  if (size_x_ == 0 || size_y_ == 0 || resolution_ <= 0.0) {
    origin_x_ = new_origin_x;
    origin_y_ = new_origin_y;
    return;
  }

  const int cell_ox = static_cast<int>(std::floor((new_origin_x - origin_x_) / resolution_));
  const int cell_oy = static_cast<int>(std::floor((new_origin_y - origin_y_) / resolution_));

  if (cell_ox == 0 && cell_oy == 0) {
    return;
  }

  std::vector<ElevationCell> shifted(cells_.size(), ElevationCell{});

  for (unsigned int ny = 0; ny < size_y_; ++ny) {
    const int old_y = static_cast<int>(ny) + cell_oy;
    if (old_y < 0 || old_y >= static_cast<int>(size_y_)) {
      continue;
    }
    for (unsigned int nx = 0; nx < size_x_; ++nx) {
      const int old_x = static_cast<int>(nx) + cell_ox;
      if (old_x < 0 || old_x >= static_cast<int>(size_x_)) {
        continue;
      }
      shifted[index(nx, ny)] =
        cells_[index(static_cast<unsigned int>(old_x), static_cast<unsigned int>(old_y))];
    }
  }

  cells_.swap(shifted);
  origin_x_ += cell_ox * resolution_;
  origin_y_ += cell_oy * resolution_;
}

void ElevationSlopeGrid::clear()
{
  std::fill(cells_.begin(), cells_.end(), ElevationCell{});
}

bool ElevationSlopeGrid::worldToMap(
  double wx, double wy, unsigned int & mx, unsigned int & my) const
{
  if (resolution_ <= 0.0 || wx < origin_x_ || wy < origin_y_) {
    return false;
  }

  const auto cx = static_cast<unsigned int>((wx - origin_x_) / resolution_);
  const auto cy = static_cast<unsigned int>((wy - origin_y_) / resolution_);
  if (cx >= size_x_ || cy >= size_y_) {
    return false;
  }

  mx = cx;
  my = cy;
  return true;
}

void ElevationSlopeGrid::mapToWorld(
  unsigned int mx, unsigned int my, double & wx, double & wy) const
{
  wx = origin_x_ + (static_cast<double>(mx) + 0.5) * resolution_;
  wy = origin_y_ + (static_cast<double>(my) + 0.5) * resolution_;
}

bool ElevationSlopeGrid::addPoint(double wx, double wy, double wz, double stamp)
{
  if (!std::isfinite(wx) || !std::isfinite(wy) || !std::isfinite(wz)) {
    return false;
  }

  unsigned int mx = 0;
  unsigned int my = 0;
  if (!worldToMap(wx, wy, mx, my)) {
    return false;
  }

  ElevationCell & cell = cells_[index(mx, my)];
  const float zf = static_cast<float>(wz);

  if (!cell.has_data) {
    cell.has_data = true;
    cell.last_stamp = stamp;
    cell.scan_z_sum = zf;
    cell.scan_z_min = zf;
    cell.scan_z_max = zf;
    cell.scan_count = 1;
    cell.z_mean = zf;
    cell.prev_z_mean = zf;
    return true;
  }

  if (stamp > cell.last_stamp) {
    // New LiDAR scan: preserve previous mean for EMA smoothing, reset per-scan min/max
    cell.prev_z_mean = cell.z_mean;
    cell.last_stamp = stamp;
    cell.scan_z_sum = zf;
    cell.scan_z_min = zf;
    cell.scan_z_max = zf;
    cell.scan_count = 1;
    const float alpha = static_cast<float>(std::clamp(config_.ema_alpha, 0.05, 1.0));
    cell.z_mean = (1.0f - alpha) * cell.prev_z_mean + alpha * zf;
  } else {
    // Additional point from the same LiDAR scan
    cell.scan_z_sum += zf;
    cell.scan_z_min = std::min(cell.scan_z_min, zf);
    cell.scan_z_max = std::max(cell.scan_z_max, zf);
    if (cell.scan_count < std::numeric_limits<uint16_t>::max()) {
      ++cell.scan_count;
    }
    const float scan_mean = cell.scan_z_sum / static_cast<float>(cell.scan_count);
    if (cell.prev_z_mean == cell.z_mean && cell.scan_count == 2) {
      // Still on the very first scan for this cell: use exact scan mean
      cell.z_mean = scan_mean;
      cell.prev_z_mean = scan_mean;
    } else {
      const float alpha = static_cast<float>(std::clamp(config_.ema_alpha, 0.05, 1.0));
      cell.z_mean = (1.0f - alpha) * cell.prev_z_mean + alpha * scan_mean;
    }
  }

  return true;
}

bool ElevationSlopeGrid::isCellValid(const ElevationCell & cell, double current_stamp) const
{
  if (!cell.has_data) {
    return false;
  }
  if (config_.observation_persistence > 0.0 &&
    (current_stamp - cell.last_stamp) > config_.observation_persistence)
  {
    return false;
  }
  return true;
}

double ElevationSlopeGrid::computeSlopeDeg(
  unsigned int mx, unsigned int my, double current_stamp) const
{
  if (mx >= size_x_ || my >= size_y_) {
    return -1.0;
  }

  const ElevationCell & center = cells_[index(mx, my)];
  if (!isCellValid(center, current_stamp)) {
    return -1.0;
  }

  const int radius_cells = std::max(1, static_cast<int>(std::ceil(config_.fit_radius / resolution_)));
  const double radius_sq = config_.fit_radius * config_.fit_radius;

  const int x_min = std::max(0, static_cast<int>(mx) - radius_cells);
  const int x_max = std::min(static_cast<int>(size_x_) - 1, static_cast<int>(mx) + radius_cells);
  const int y_min = std::max(0, static_cast<int>(my) - radius_cells);
  const int y_max = std::min(static_cast<int>(size_y_) - 1, static_cast<int>(my) + radius_cells);

  // Pass 1: accumulate centroid in local cell-offset meters (avoids large-coordinate cancellation)
  double sum_x = 0.0;
  double sum_y = 0.0;
  double sum_z = 0.0;
  int count = 0;

  for (int ny = y_min; ny <= y_max; ++ny) {
    const double dy = static_cast<double>(ny - static_cast<int>(my)) * resolution_;
    for (int nx = x_min; nx <= x_max; ++nx) {
      const double dx = static_cast<double>(nx - static_cast<int>(mx)) * resolution_;
      if (dx * dx + dy * dy > radius_sq) {
        continue;
      }
      const ElevationCell & cell =
        cells_[index(static_cast<unsigned int>(nx), static_cast<unsigned int>(ny))];
      if (!isCellValid(cell, current_stamp)) {
        continue;
      }
      sum_x += dx;
      sum_y += dy;
      sum_z += static_cast<double>(cell.z_mean);
      ++count;
    }
  }

  if (count < config_.min_fit_cells) {
    return -1.0;
  }

  const double mean_x = sum_x / static_cast<double>(count);
  const double mean_y = sum_y / static_cast<double>(count);
  const double mean_z = sum_z / static_cast<double>(count);

  // Pass 2: build centered 2x2 normal equations for z = a*x + b*y + c
  double sxx = 0.0;
  double syy = 0.0;
  double sxy = 0.0;
  double sxz = 0.0;
  double syz = 0.0;

  for (int ny = y_min; ny <= y_max; ++ny) {
    const double dy = static_cast<double>(ny - static_cast<int>(my)) * resolution_;
    for (int nx = x_min; nx <= x_max; ++nx) {
      const double dx = static_cast<double>(nx - static_cast<int>(mx)) * resolution_;
      if (dx * dx + dy * dy > radius_sq) {
        continue;
      }
      const ElevationCell & cell =
        cells_[index(static_cast<unsigned int>(nx), static_cast<unsigned int>(ny))];
      if (!isCellValid(cell, current_stamp)) {
        continue;
      }
      const double cx = dx - mean_x;
      const double cy = dy - mean_y;
      const double cz = static_cast<double>(cell.z_mean) - mean_z;
      sxx += cx * cx;
      syy += cy * cy;
      sxy += cx * cy;
      sxz += cx * cz;
      syz += cy * cz;
    }
  }

  const double det = sxx * syy - sxy * sxy;
  double grad_mag = 0.0;

  if (std::abs(det) >= kDetEpsilon) {
    // Full 2D plane gradient
    const double a = (syy * sxz - sxy * syz) / det;
    const double b = (sxx * syz - sxy * sxz) / det;
    grad_mag = std::hypot(a, b);
  } else {
    // Degenerate / collinear points (e.g., single LiDAR ring): compute 1D slope lower bound
    const double trace = sxx + syy;
    if (trace < kTraceEpsilon) {
      return -1.0;
    }
    grad_mag = std::hypot(sxz, syz) / trace;
  }

  return std::atan(grad_mag) * kRadToDeg;
}

uint8_t ElevationSlopeGrid::computeCost(
  unsigned int mx, unsigned int my, double current_stamp) const
{
  if (mx >= size_x_ || my >= size_y_) {
    return kNoInformation;
  }

  const ElevationCell & center = cells_[index(mx, my)];
  if (!isCellValid(center, current_stamp)) {
    return kNoInformation;
  }

  if (static_cast<double>(center.scan_z_max - center.scan_z_min) >= config_.max_step_height) {
    return kLethalObstacle;
  }

  const int x_min = std::max(0, static_cast<int>(mx) - 1);
  const int x_max = std::min(static_cast<int>(size_x_) - 1, static_cast<int>(mx) + 1);
  const int y_min = std::max(0, static_cast<int>(my) - 1);
  const int y_max = std::min(static_cast<int>(size_y_) - 1, static_cast<int>(my) + 1);

  for (int ny = y_min; ny <= y_max; ++ny) {
    for (int nx = x_min; nx <= x_max; ++nx) {
      if (nx == static_cast<int>(mx) && ny == static_cast<int>(my)) {
        continue;
      }
      const ElevationCell & neighbor =
        cells_[index(static_cast<unsigned int>(nx), static_cast<unsigned int>(ny))];
      if (!isCellValid(neighbor, current_stamp)) {
        continue;
      }
      if (std::abs(static_cast<double>(neighbor.z_mean - center.z_mean)) >= config_.max_step_height)
      {
        return kLethalObstacle;
      }
    }
  }

  const double slope_deg = computeSlopeDeg(mx, my, current_stamp);
  if (slope_deg < 0.0) {
    return kNoInformation;
  }

  if (slope_deg <= config_.max_safe_slope_deg) {
    return kFreeSpace;
  }

  if (slope_deg >= config_.max_traversable_slope_deg) {
    return kLethalObstacle;
  }

  const double ratio = (slope_deg - config_.max_safe_slope_deg) /
    (config_.max_traversable_slope_deg - config_.max_safe_slope_deg);
  const double scaled = 1.0 + ratio * static_cast<double>(config_.max_traversable_cost - 1);
  return static_cast<uint8_t>(std::clamp(std::lround(scaled), 1L,
      static_cast<long>(config_.max_traversable_cost)));
}

}  // namespace rover_slope_layer