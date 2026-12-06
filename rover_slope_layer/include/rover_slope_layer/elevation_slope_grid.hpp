#ifndef ROVER_SLOPE_LAYER__ELEVATION_SLOPE_GRID_HPP_
#define ROVER_SLOPE_LAYER__ELEVATION_SLOPE_GRID_HPP_

#include <cstdint>
#include <vector>

namespace rover_slope_layer
{

// Standard Nav2 costmap_2d values to keep this class ros-independent
constexpr uint8_t kFreeSpace = 0;
constexpr uint8_t kLethalObstacle = 254;
constexpr uint8_t kNoInformation = 255;

struct SlopeGridConfig
{
  double max_safe_slope_deg{5.0};          // <= this angle -> FREE_SPACE (0)
  double max_traversable_slope_deg{20.0};  // >= this angle -> LETHAL_OBSTACLE (254)
  double max_step_height{0.20};            // vertical jump (m) -> LETHAL_OBSTACLE (254)
  double fit_radius{0.40};                 // neighborhood radius (m) for plane fitting
  int min_fit_cells{4};                    // minimum valid cells required for plane fit
  uint8_t max_traversable_cost{150};       // max graded cost just below lethal threshold
  double ema_alpha{0.35};                  // smoothing weight for multi-scan z_mean updates
  double observation_persistence{0.0};     // seconds before stale cells expire (0 = infinite)
};

struct ElevationCell
{
  float z_mean{0.0f};
  float prev_z_mean{0.0f};
  float scan_z_sum{0.0f};
  float scan_z_min{0.0f};
  float scan_z_max{0.0f};
  double last_stamp{-1.0};
  uint16_t scan_count{0};
  bool has_data{false};
};

class ElevationSlopeGrid
{
public:
  explicit ElevationSlopeGrid(const SlopeGridConfig & config = SlopeGridConfig{});

  void setConfig(const SlopeGridConfig & config);
  const SlopeGridConfig & config() const { return config_; }

  void resize(
    unsigned int size_x, unsigned int size_y, double resolution,
    double origin_x, double origin_y);

  void updateOrigin(double new_origin_x, double new_origin_y);

  void clear();

  bool addPoint(double wx, double wy, double wz, double stamp);

  double computeSlopeDeg(unsigned int mx, unsigned int my, double current_stamp) const;

  uint8_t computeCost(unsigned int mx, unsigned int my, double current_stamp) const;

  bool worldToMap(double wx, double wy, unsigned int & mx, unsigned int & my) const;
  void mapToWorld(unsigned int mx, unsigned int my, double & wx, double & wy) const;

  unsigned int sizeX() const { return size_x_; }
  unsigned int sizeY() const { return size_y_; }
  double resolution() const { return resolution_; }
  double originX() const { return origin_x_; }
  double originY() const { return origin_y_; }

private:
  bool isCellValid(const ElevationCell & cell, double current_stamp) const;
  std::size_t index(unsigned int mx, unsigned int my) const
  {
    return static_cast<std::size_t>(my) * size_x_ + mx;
  }

  SlopeGridConfig config_;
  unsigned int size_x_{0};
  unsigned int size_y_{0};
  double resolution_{0.1};
  double origin_x_{0.0};
  double origin_y_{0.0};
  std::vector<ElevationCell> cells_;
};

}  // namespace rover_slope_layer

#endif  // ROVER_SLOPE_LAYER__ELEVATION_SLOPE_GRID_HPP_