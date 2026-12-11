#ifndef ROVER_SLOPE_LAYER__SLOPE_LAYER_HPP_
#define ROVER_SLOPE_LAYER__SLOPE_LAYER_HPP_

#include <limits>
#include <mutex>
#include <string>

#include "nav2_costmap_2d/layer.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"

#include "rover_slope_layer/elevation_slope_grid.hpp"

namespace rover_slope_layer
{

    class SlopeLayer : public nav2_costmap_2d::Layer
    {
    public:
        SlopeLayer();
        ~SlopeLayer() override = default;

        void onInitialize() override;
        void updateBounds(
          double robot_x, double robot_y, double robot_yaw,
          double * min_x, double * min_y, double * max_x, double * max_y) override;
        void updateCosts(
          nav2_costmap_2d::Costmap2D & master_grid,
          int min_i, int min_j, int max_i, int max_j) override;
        void matchSize() override;
        void reset() override;
        bool isClearable() override { return true; }

    private:
        void pointCloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr & msg);

        nav2::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;

        std::string pointcloud_topic_{"/points"};
        std::string global_frame_{"odom"};
        double min_range_{0.8};
        double max_range_{14.0};
        double transform_tolerance_{0.25};

        mutable std::mutex grid_mutex_;
        ElevationSlopeGrid grid_;

        bool has_dirty_bounds_{false};
        bool need_full_update_{true};
        double dirty_min_x_{std::numeric_limits<double>::max()};
        double dirty_min_y_{std::numeric_limits<double>::max()};
        double dirty_max_x_{std::numeric_limits<double>::lowest()};
        double dirty_max_y_{std::numeric_limits<double>::lowest()};
        double last_cloud_stamp_{0.0};

        uint64_t cost_update_count_{0};
        double cost_update_total_ms_{0.0};
        double cost_update_max_ms_{0.0};
    };

}  // namespace rover_slope_layer

#endif  // ROVER_SLOPE_LAYER__SLOPE_LAYER_HPP_