#include "rclcpp/rclcpp.hpp"

namespace rover_slope_layer
{
void placeholder_init()
{
  auto logger = rclcpp::get_logger("rover_slope_layer");
  RCLCPP_INFO(logger, "Slope layer library loaded.");
}
}  // namespace rover_slope_layer
