// include/test_c/grid_layer.hpp

#ifndef GRID_LAYER_HPP_
#define GRID_LAYER_HPP_

#include "rclcpp/rclcpp.hpp"
#include "nav2_costmap_2d/layer.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"

namespace test_c
{

class GridLayer : public nav2_costmap_2d::Layer
{
public:
    GridLayer();
    virtual void onInitialize() override;
    virtual void updateBounds(
        double robot_x, double robot_y, double robot_yaw,
        double *min_x, double *min_y,
        double *max_x, double *max_y) override;
    virtual void updateCosts(
        nav2_costmap_2d::Costmap2D &master_grid,
        int min_i, int min_j,
        int max_i, int max_j) override;
    virtual void reset() override;
    virtual bool isClearable() override { return true; }

private:
    void gridCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);

    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_sub_;
    nav_msgs::msg::OccupancyGrid::SharedPtr latest_grid_;
    std::string grid_topic_;
    bool grid_received_;
};

}  // namespace test_c

#endif