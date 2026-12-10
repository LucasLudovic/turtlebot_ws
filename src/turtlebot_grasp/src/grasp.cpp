#include "turtlebot_grasp/grasp.hpp"
#include <algorithm>
#include <cmath>
#include <moveit/move_group_interface/move_group_interface.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace
{
    constexpr double BOTTLE_RADIUS = 0.03;
    constexpr double SEARCH_RADIUS = 0.18;
    constexpr double STANDOFF_DISTANCE = 0.42;
    constexpr double GRASP_DISTANCE = 0.26;
} // namespace

grasp::Grasp::Grasp() : rclcpp::Node("grasp_node"), tf_buffer_(this->get_clock()), tf_listener_(tf_buffer_)
{
    this->declare_parameter("bottle_x", 4.35);
    this->declare_parameter("bottle_y", 1.0);

    this->velocity_pub_ = this->create_publisher<TwistStamped>("cmd_vel", 10);
    this->scan_sub_ = this->create_subscription<LaserScan>("scan", rclcpp::SensorDataQoS(),
                                                           [this](LaserScan::SharedPtr scan) { this->scan_ = scan; });

    this->service_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    this->grasp_service_ = this->create_service<Trigger>(
        "grasp", [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response)
        { response->success = this->grasp_(); }, rclcpp::ServicesQoS(), this->service_group_);
    this->place_service_ = this->create_service<Trigger>(
        "place", [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response)
        { response->success = this->place_(); }, rclcpp::ServicesQoS(), this->service_group_);
}

bool grasp::Grasp::grasp_()
{
    this->drive_to_(this->locate_bottle_(), STANDOFF_DISTANCE);
    PointStamped bottle = this->locate_bottle_();

    if (!this->move_("gripper", "open") || !this->move_("arm", "grasp")) {
        return false;
    }
    this->drive_to_(bottle, GRASP_DISTANCE);
    return this->move_("gripper", "close") && this->move_("arm", "carry");
}

bool grasp::Grasp::place_()
{
    if (!this->move_("arm", "grasp") || !this->move_("gripper", "open")) {
        return false;
    }

    PointStamped bottle;
    bottle.header.frame_id = "base_footprint";
    bottle.point.x = GRASP_DISTANCE;
    this->drive_to_(this->transform_(bottle, "odom"), STANDOFF_DISTANCE);
    return this->move_("arm", "home");
}

grasp::PointStamped grasp::Grasp::locate_bottle_()
{
    LaserScan::SharedPtr scan = this->scan_;
    PointStamped bottle;
    bottle.header.frame_id = "map";
    bottle.point.x = this->get_parameter("bottle_x").as_double();
    bottle.point.y = this->get_parameter("bottle_y").as_double();
    bottle = this->transform_(bottle, scan->header.frame_id);

    double sum_x = 0.0;
    double sum_y = 0.0;
    int count = 0;
    for (std::size_t i = 0; i < scan->ranges.size(); ++i) {
        double angle = scan->angle_min + i * scan->angle_increment;
        double x = scan->ranges[i] * std::cos(angle);
        double y = scan->ranges[i] * std::sin(angle);
        if (std::hypot(x - bottle.point.x, y - bottle.point.y) < SEARCH_RADIUS) {
            sum_x += x;
            sum_y += y;
            ++count;
        }
    }

    if (count == 0) {
        RCLCPP_WARN(this->get_logger(), "Bottle not seen");
        return this->transform_(bottle, "odom");
    }

    double scale = 1.0 / count + BOTTLE_RADIUS * M_PI_4 / std::hypot(sum_x, sum_y);
    bottle.point.x = sum_x * scale;
    bottle.point.y = sum_y * scale;
    return this->transform_(bottle, "odom");
}

void grasp::Grasp::drive_to_(const PointStamped& target, double distance)
{
    rclcpp::WallRate rate(20);
    TwistStamped velocity;

    while (rclcpp::ok()) {
        geometry_msgs::msg::Point point = this->transform_(target, "base_footprint").point;
        double bearing = std::atan2(point.y, point.x);
        double error = std::hypot(point.x, point.y) - distance;
        if (std::abs(bearing) < 0.02 && std::abs(error) < 0.01) {
            break;
        }

        velocity.header.stamp = this->now();
        velocity.twist.angular.z = std::clamp(1.5 * bearing, -0.5, 0.5);
        velocity.twist.linear.x = std::abs(bearing) < 0.1 ? std::clamp(error, -0.05, 0.05) : 0.0;
        this->velocity_pub_->publish(velocity);
        rate.sleep();
    }
    this->velocity_pub_->publish(TwistStamped());
}

bool grasp::Grasp::move_(const std::string& group, const std::string& pose)
{
    RCLCPP_INFO(this->get_logger(), "%s: %s", group.c_str(), pose.c_str());
    moveit::planning_interface::MoveGroupInterface move_group(this->shared_from_this(), group);
    move_group.setNamedTarget(pose);
    return static_cast<bool>(move_group.move());
}

grasp::PointStamped grasp::Grasp::transform_(const PointStamped& point, const std::string& frame)
{
    PointStamped latest = point;
    latest.header.stamp = rclcpp::Time(0);
    return this->tf_buffer_.transform(latest, frame, tf2::durationFromSec(1.0));
}
