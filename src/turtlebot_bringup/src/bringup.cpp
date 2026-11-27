#include "turtlebot_bringup/bringup.hpp"
#include <cstdlib>
#include <memory>
#include "rclcpp/rclcpp.hpp"

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<bringup::Bringup>());
    rclcpp::shutdown();
    return EXIT_SUCCESS;
}
