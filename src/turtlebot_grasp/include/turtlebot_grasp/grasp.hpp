#pragma once

#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <string>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

namespace grasp
{
    using geometry_msgs::msg::Point;
    using geometry_msgs::msg::PointStamped;
    using geometry_msgs::msg::TwistStamped;
    using sensor_msgs::msg::LaserScan;
    using std_srvs::srv::Trigger;

    class Grasp : public rclcpp::Node
    {
        public:
            Grasp();

        private:
            bool grasp_();
            bool place_();

            std::optional<PointStamped> locate_bottle_();
            void drive_to_(const PointStamped& target, double distance);
            bool move_(const std::string& group, const std::string& pose);

            PointStamped transform_(const PointStamped& point, const std::string& frame);

            LaserScan::SharedPtr scan_;
            tf2_ros::Buffer tf_buffer_;
            tf2_ros::TransformListener tf_listener_;
            rclcpp::CallbackGroup::SharedPtr service_group_;
            rclcpp::Subscription<LaserScan>::SharedPtr scan_sub_;
            rclcpp::Publisher<TwistStamped>::SharedPtr velocity_pub_;
            rclcpp::Service<Trigger>::SharedPtr home_service_;
            rclcpp::Service<Trigger>::SharedPtr grasp_service_;
            rclcpp::Service<Trigger>::SharedPtr place_service_;
    };
} // namespace grasp
