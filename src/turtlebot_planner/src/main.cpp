#include <memory>
#include <rclcpp/utilities.hpp>
#include "rclcpp/rclcpp.hpp"
#include "turtlebot_planner/planner.hpp"

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<planner::Planner>();
    if (node->run()) {
        RCLCPP_INFO(node->get_logger(), "Mission complete");
        if (node->save_map()) {
            RCLCPP_INFO(node->get_logger(), "Map saved");
        } else {
            RCLCPP_ERROR(node->get_logger(), "Map not saved");
        }
        rclcpp::shutdown();
        return 0;
    }
    RCLCPP_ERROR(node->get_logger(), "Mission failed");
    rclcpp::shutdown();
    return 1;
}
