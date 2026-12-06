#include "turtlebot_planner/planner.hpp"
#include <memory>
#include <rclcpp/utilities.hpp>
#include "rclcpp/rclcpp.hpp"

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<planner::Planner>());
    rclcpp::shutdown();
    return 0;
}
