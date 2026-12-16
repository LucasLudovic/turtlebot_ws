#pragma once

#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <nav2_msgs/srv/save_map.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_srvs/srv/trigger.hpp>

namespace planner
{
    using NavigateToPose = nav2_msgs::action::NavigateToPose;
    using nav2_msgs::srv::SaveMap;
    using std_srvs::srv::Trigger;

    class Planner : public rclcpp::Node
    {
        public:
            Planner();
            bool run();
            bool save_map();

        private:
            bool home_();
            bool navigate_to_(double x, double y);
            bool call_(const rclcpp::Client<Trigger>::SharedPtr& client);

            rclcpp_action::Client<NavigateToPose>::SharedPtr move_client_;
            rclcpp::Client<Trigger>::SharedPtr home_client_;
            rclcpp::Client<Trigger>::SharedPtr grasp_client_;
            rclcpp::Client<Trigger>::SharedPtr place_client_;
            rclcpp::Client<SaveMap>::SharedPtr save_map_client_;
    };
} // namespace planner
