#include "turtlebot_planner/planner.hpp"
#include <chrono>
#include <rclcpp/logging.hpp>

planner::Planner::Planner() : Node("planner_node")
{
    this->declare_parameter("target_x", 2.0);
    this->declare_parameter("target_y", 0.5);
    this->declare_parameter("spawn_x", -2.0);
    this->declare_parameter("spawn_y", -0.5);

    this->move_client_ = rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");

    this->timer_ = this->create_wall_timer(std::chrono::seconds(1), [this]() { this->send_goal_(); });
}

void planner::Planner::send_goal_()
{
    if (this->waiting_answer_) {
        return;
    }
    if (!this->move_client_->action_server_is_ready()) {
        RCLCPP_INFO(this->get_logger(), "Nav2 not ready");
        return;
    }

    double x = this->get_parameter("target_x").as_double() - this->get_parameter("spawn_x").as_double();
    double y = this->get_parameter("target_y").as_double() - this->get_parameter("spawn_y").as_double();

    NavigateToPose::Goal goal;
    goal.pose.header.frame_id = "map";
    goal.pose.pose.position.x = x;
    goal.pose.pose.position.y = y;
    goal.pose.pose.orientation.w = 1.0;

    rclcpp_action::Client<NavigateToPose>::SendGoalOptions options;
    options.goal_response_callback = [this](GoalHandle::SharedPtr handle)
    {
        this->waiting_answer_ = false;
        if (!handle) {
            RCLCPP_WARN(this->get_logger(), "Goal rejected, retry");
            return;
        }
        RCLCPP_INFO(this->get_logger(), "Goal accepted");
        this->timer_->cancel();
    };
    options.result_callback = [this](const GoalHandle::WrappedResult& result) { this->on_result_(result); };

    this->waiting_answer_ = true;
    this->move_client_->async_send_goal(goal, options);

    RCLCPP_INFO(this->get_logger(), "Goal sent: %f %f", x, y);
    // this->grasp_client_->async_send_goal(goal, options);
}

void planner::Planner::on_result_(const GoalHandle::WrappedResult& result)
{
    if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
        RCLCPP_INFO(this->get_logger(), "Goal reached");
        return;
    }
    RCLCPP_ERROR(this->get_logger(), "Goal failed");
}
