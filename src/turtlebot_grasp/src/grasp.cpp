#include "turtlebot_grasp/grasp.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <moveit/move_group_interface/move_group_interface.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <vector>

namespace
{
    constexpr double BOTTLE_RADIUS = 0.0325;
    constexpr double WIDTH_TOLERANCE = 0.025;
    constexpr double OBJECT_GAP = 0.06;
    constexpr double MIN_RANGE = 0.12;
    constexpr double SEARCH_RANGE = 1.0;
    constexpr double STANDOFF_DISTANCE = 0.42;

    double distance_between(const grasp::Point& a, const grasp::Point& b) { return std::hypot(a.x - b.x, a.y - b.y); }
} // namespace

grasp::Grasp::Grasp() : rclcpp::Node("grasp_node"), tf_buffer_(this->get_clock()), tf_listener_(tf_buffer_)
{
    this->declare_parameter("grasp_distance", 0.26);
    this->declare_parameter("side_offset", 0.0);

    this->velocity_pub_ = this->create_publisher<TwistStamped>("cmd_vel", 10);
    this->scan_sub_ = this->create_subscription<LaserScan>("scan", rclcpp::SensorDataQoS(),
                                                           [this](LaserScan::SharedPtr scan) { this->scan_ = scan; });

    this->service_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    this->home_service_ = this->create_service<Trigger>(
        "home", [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response)
        { response->success = this->move_("arm", "home"); }, rclcpp::ServicesQoS(), this->service_group_);
    this->grasp_service_ = this->create_service<Trigger>(
        "grasp", [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response)
        { response->success = this->grasp_(); }, rclcpp::ServicesQoS(), this->service_group_);
    this->place_service_ = this->create_service<Trigger>(
        "place", [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response)
        { response->success = this->place_(); }, rclcpp::ServicesQoS(), this->service_group_);
}

bool grasp::Grasp::grasp_()
{
    std::optional<PointStamped> bottle = this->locate_bottle_();
    if (!bottle) {
        return false;
    }
    this->drive_to_(*bottle, STANDOFF_DISTANCE);

    bottle = this->locate_bottle_();
    if (!bottle || !this->move_("gripper", "open") || !this->move_("arm", "grasp")) {
        return false;
    }
    this->drive_to_(*bottle, this->get_parameter("grasp_distance").as_double());
    this->move_("gripper", "close");
    return this->move_("arm", "carry");
}

bool grasp::Grasp::place_()
{
    if (!this->move_("arm", "grasp") || !this->move_("gripper", "open")) {
        return false;
    }

    PointStamped bottle;
    bottle.header.frame_id = "base_footprint";
    bottle.point.x = this->get_parameter("grasp_distance").as_double();
    bottle.point.y = this->get_parameter("side_offset").as_double();
    this->drive_to_(this->transform_(bottle, "odom"), STANDOFF_DISTANCE);
    return this->move_("arm", "home");
}

std::optional<grasp::PointStamped> grasp::Grasp::locate_bottle_()
{
    rclcpp::sleep_for(std::chrono::seconds(1));
    LaserScan::SharedPtr scan = this->scan_;

    std::vector<std::vector<Point>> objects;
    std::size_t size = scan->ranges.size();
    for (std::size_t i = 0; i < size; ++i) {
        std::size_t index = (i + size / 2) % size;
        double angle = scan->angle_min + index * scan->angle_increment;
        double range = scan->ranges[index];
        if (!std::isfinite(range) || range < MIN_RANGE) {
            continue;
        }

        Point point;
        point.x = range * std::cos(angle);
        point.y = range * std::sin(angle);
        if (objects.empty() || distance_between(objects.back().back(), point) > OBJECT_GAP) {
            objects.emplace_back();
        }
        objects.back().push_back(point);
    }

    // Keep the closest object that is as wide as the bottle
    std::optional<PointStamped> bottle;
    double closest_range = SEARCH_RANGE;
    for (const std::vector<Point>& object : objects) {
        Point center;
        for (const Point& point : object) {
            center.x += point.x / object.size();
            center.y += point.y / object.size();
        }

        double range = std::hypot(center.x, center.y);
        double width = distance_between(object.front(), object.back()) + range * scan->angle_increment;
        if (range > closest_range || std::abs(width - 2 * BOTTLE_RADIUS) > WIDTH_TOLERANCE) {
            continue;
        }

        RCLCPP_INFO(this->get_logger(), "Bottle candidate: %.2f m, %.0f deg, %.3f m wide", range,
                    std::atan2(center.y, center.x) * 180.0 / M_PI, width);
        closest_range = range;

        double scale = 1.0 + BOTTLE_RADIUS * M_PI_4 / range;
        bottle.emplace();
        bottle->header.frame_id = scan->header.frame_id;
        bottle->point.x = center.x * scale;
        bottle->point.y = center.y * scale;
    }

    if (!bottle) {
        RCLCPP_WARN(this->get_logger(), "Bottle not found");
        return std::nullopt;
    }
    return this->transform_(*bottle, "odom");
}

void grasp::Grasp::drive_to_(const PointStamped& target, double distance)
{
    double side_offset = this->get_parameter("side_offset").as_double();
    rclcpp::WallRate rate(20);
    TwistStamped velocity;

    while (rclcpp::ok()) {
        Point point = this->transform_(target, "base_footprint").point;
        double bearing = std::atan2(point.y - side_offset, point.x);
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
