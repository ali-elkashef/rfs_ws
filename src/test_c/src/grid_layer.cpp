// src/grid_layer.cpp

#include "test_c/grid_layer.hpp"
#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(test_c::GridLayer, nav2_costmap_2d::Layer)

namespace test_c
{

GridLayer::GridLayer()
    : grid_received_(false)
{
}

void GridLayer::onInitialize()
{
    auto node = node_.lock();
    if (!node) {
        throw std::runtime_error("Failed to lock node");
    }

    // Read the topic name from YAML config
    declareParameter("grid_topic", rclcpp::ParameterValue("/lidar_costmap"));
    node->get_parameter(name_ + ".grid_topic", grid_topic_);

    // Subscribe to the OccupancyGrid from your Python node
    grid_sub_ = node->create_subscription<nav_msgs::msg::OccupancyGrid>(
        grid_topic_, 10,
        std::bind(&GridLayer::gridCallback, this, std::placeholders::_1)
    );

    RCLCPP_INFO(node->get_logger(),
        "GridLayer initialized! Subscribing to: %s", grid_topic_.c_str());
}

void GridLayer::gridCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
{
    latest_grid_ = msg;
    grid_received_ = true;
}

void GridLayer::updateBounds(
    double robot_x, double robot_y, double /*robot_yaw*/,
    double *min_x, double *min_y,
    double *max_x, double *max_y)
{
    if (!grid_received_ || !latest_grid_) return;

    double grid_min_x = latest_grid_->info.origin.position.x + robot_x;
    double grid_min_y = latest_grid_->info.origin.position.y + robot_y;
    double grid_max_x = grid_min_x + latest_grid_->info.width * latest_grid_->info.resolution;
    double grid_max_y = grid_min_y + latest_grid_->info.height * latest_grid_->info.resolution;

    *min_x = std::min(*min_x, grid_min_x);
    *min_y = std::min(*min_y, grid_min_y);
    *max_x = std::max(*max_x, grid_max_x);
    *max_y = std::max(*max_y, grid_max_y);
}

void GridLayer::updateCosts(
    nav2_costmap_2d::Costmap2D &master_grid,
    int /*min_i*/, int /*min_j*/,
    int /*max_i*/, int /*max_j*/)
{
    if (!grid_received_ || !latest_grid_) return;

    double resolution = latest_grid_->info.resolution;
    double origin_x = latest_grid_->info.origin.position.x;
    double origin_y = latest_grid_->info.origin.position.y;
    unsigned int width = latest_grid_->info.width;
    unsigned int height = latest_grid_->info.height;

    for (unsigned int row = 0; row < height; row++)
    {
        for (unsigned int col = 0; col < width; col++)
        {
            int8_t value = latest_grid_->data[row * width + col];

            // Skip unknown cells only
            if (value < 0) continue;

            // Convert grid position to world coordinates
            double world_x = origin_x + (col + 0.5) * resolution;
            double world_y = origin_y + (row + 0.5) * resolution;

            // Convert world to costmap cell
            unsigned int map_x, map_y;
            if (!master_grid.worldToMap(world_x, world_y, map_x, map_y)) {
                continue;
            }
            unsigned char cost;
            if (value == 0) {
                cost = nav2_costmap_2d::FREE_SPACE;
            } else if (value >= 90) {
                cost = nav2_costmap_2d::LETHAL_OBSTACLE;
            } else {
                cost = static_cast<unsigned char>(value * 254 / 100);
            }

            master_grid.setCost(map_x, map_y, cost);
        }
    }
}
void GridLayer::reset()
{
    grid_received_ = false;
    latest_grid_ = nullptr;
}

}  // namespace test_c