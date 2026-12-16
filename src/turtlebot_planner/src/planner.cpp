#include "turtlebot_planner/planner.hpp"
#include <chrono>
#include <rclcpp/logging.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

namespace
{
    constexpr int HOME_ATTEMPTS = 5;

    constexpr double SEARCH_OFFSETS[][2] = {{0.0, 0.0}, {0.0, -0.8}, {0.0, 0.8}, {-0.8, 0.0}, {0.8, 0.0}};
} // namespace

planner::Planner::Planner() : Node("planner_node"), tf_buffer_(this->get_clock()), tf_listener_(tf_buffer_)
{
    this->declare_parameter("target_x", 2.0);
    this->declare_parameter("target_y", 0.5);
    this->declare_parameter("spawn_x", -2.0);
    this->declare_parameter("spawn_y", -0.5);

    this->move_client_ = rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");
    this->home_client_ = this->create_client<Trigger>("home");
    this->grasp_client_ = this->create_client<Trigger>("grasp");
    this->place_client_ = this->create_client<Trigger>("place");
    this->save_map_client_ = this->create_client<SaveMap>("map_saver/save_map");
}

bool planner::Planner::run()
{
    double x = this->get_parameter("target_x").as_double() - this->get_parameter("spawn_x").as_double();
    double y = this->get_parameter("target_y").as_double() - this->get_parameter("spawn_y").as_double();

    if (!this->home_()) {
        return false;
    }

    this->start_ =
        this->tf_buffer_.lookupTransform("map", "base_footprint", tf2::TimePointZero, tf2::durationFromSec(30));
    return this->search_(x, y) && this->navigate_to_(0.0, 0.0) && this->call_(this->place_client_);
}

bool planner::Planner::save_map()
{
    if (!this->save_map_client_->wait_for_service(std::chrono::seconds(5))) {
        return false;
    }

    auto response = this->save_map_client_->async_send_request(std::make_shared<SaveMap::Request>());
    return rclcpp::spin_until_future_complete(this->shared_from_this(), response, std::chrono::seconds(10)) ==
        rclcpp::FutureReturnCode::SUCCESS &&
        response.get()->result;
}

bool planner::Planner::home_()
{
    for (int attempt = 0; attempt < HOME_ATTEMPTS && rclcpp::ok(); ++attempt) {
        if (this->call_(this->home_client_)) {
            return true;
        }
        RCLCPP_WARN(this->get_logger(), "Arm not at home, retry");
        rclcpp::sleep_for(std::chrono::seconds(1));
    }
    return false;
}

bool planner::Planner::search_(double x, double y)
{
    for (const auto& [dx, dy] : SEARCH_OFFSETS) {
        if (this->navigate_to_(x + dx, y + dy) && this->call_(this->grasp_client_)) {
            return true;
        }
    }
    return false;
}

bool planner::Planner::navigate_to_(double x, double y)
{
    NavigateToPose::Goal goal;
    goal.pose.pose.position.x = x;
    goal.pose.pose.position.y = y;
    goal.pose.pose.orientation.w = 1.0;
    tf2::doTransform(goal.pose, goal.pose, this->start_);
    goal.pose.header.frame_id = "map";

    while (this->move_client_->wait_for_action_server()) {
        RCLCPP_INFO(this->get_logger(), "Navigate to: %f %f", x, y);
        auto response = this->move_client_->async_send_goal(goal);
        if (rclcpp::spin_until_future_complete(this->shared_from_this(), response) !=
            rclcpp::FutureReturnCode::SUCCESS) {
            return false;
        }

        if (auto handle = response.get()) {
            auto result = this->move_client_->async_get_result(handle);
            return rclcpp::spin_until_future_complete(this->shared_from_this(), result) ==
                rclcpp::FutureReturnCode::SUCCESS &&
                result.get().code == rclcpp_action::ResultCode::SUCCEEDED;
        }
        RCLCPP_WARN(this->get_logger(), "Goal rejected, retry");
        rclcpp::sleep_for(std::chrono::seconds(1));
    }
    return false;
}

bool planner::Planner::call_(const rclcpp::Client<Trigger>::SharedPtr& client)
{
    RCLCPP_INFO(this->get_logger(), "Call: %s", client->get_service_name());
    if (!client->wait_for_service()) {
        return false;
    }

    auto response = client->async_send_request(std::make_shared<Trigger::Request>());
    return rclcpp::spin_until_future_complete(this->shared_from_this(), response) ==
        rclcpp::FutureReturnCode::SUCCESS &&
        response.get()->success;
}
