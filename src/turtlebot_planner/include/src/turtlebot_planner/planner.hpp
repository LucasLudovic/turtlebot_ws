#pragma once

#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <nav2_msgs/srv/save_map.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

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
            bool search_(double x, double y);
            bool navigate_to_(double x, double y);
            bool call_(const rclcpp::Client<Trigger>::SharedPtr& client);

            tf2_ros::Buffer tf_buffer_;
            tf2_ros::TransformListener tf_listener_;
            geometry_msgs::msg::TransformStamped start_;

            rclcpp_action::Client<NavigateToPose>::SharedPtr move_client_;
            rclcpp::Client<Trigger>::SharedPtr home_client_;
            rclcpp::Client<Trigger>::SharedPtr grasp_client_;
            rclcpp::Client<Trigger>::SharedPtr place_client_;
            rclcpp::Client<SaveMap>::SharedPtr save_map_client_;
    };
} // namespace planner
