#pragma once

#include <rclcpp/node.hpp>

namespace bringup
{
    class Bringup : public rclcpp::Node
    {
        public:
            Bringup() : Node("bringup_node"){};

        private:
    };
} // namespace bringup
