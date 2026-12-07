#pragma once

#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

namespace planner
{
    using NavigateToPose = nav2_msgs::action::NavigateToPose;
    using GoalHandle = rclcpp_action::ClientGoalHandle<NavigateToPose>;

    class Planner : public rclcpp::Node
    {
        public:
            Planner();

        private:
            void send_goal_();
            void on_result_(const GoalHandle::WrappedResult& result);

            rclcpp_action::Client<NavigateToPose>::SharedPtr move_client_;
            // rclcpp_action::Client<GraspObject>::SharedPtr grasp_client_;
            rclcpp::TimerBase::SharedPtr timer_;
            bool waiting_answer_ = false;
    };
} // namespace planner
