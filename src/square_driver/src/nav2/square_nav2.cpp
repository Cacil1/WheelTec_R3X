#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <vector>
#include <cmath>

using NavigateToPose = nav2_msgs::action::NavigateToPose;
using GoalHandle = rclcpp_action::ClientGoalHandle<NavigateToPose>;

class SquareNavClient : public rclcpp::Node
{
public:
    SquareNavClient() : Node("square_nav2"), current_waypoint_(0)
    {
        action_client_ = rclcpp_action::create_client<NavigateToPose>(
            this, "navigate_to_pose");

        // 等待 Action Server 就绪（Nav2 启动需要一些时间）
        while (!action_client_->wait_for_action_server(std::chrono::seconds(1)))
        {
            RCLCPP_INFO(get_logger(), "等待 Nav2 navigate_to_pose 服务器...");
        }

        // 定义矩形 4 个角点 (基于 map 坐标系)
        // 假设从 (0,0) 出发，边长 2.0m，先向 +X，再向 +Y
        waypoints_.push_back(make_pose(2.0, 0.0, 0.0));   // 第 1 角点
        waypoints_.push_back(make_pose(2.0, 2.0, 90.0));  // 第 2 角点
        waypoints_.push_back(make_pose(0.0, 2.0, 180.0)); // 第 3 角点
        waypoints_.push_back(make_pose(0.0, 0.0, 270.0)); // 返回起点

        // 等待一下，然后发送第一个目标
        timer_ = create_wall_timer(std::chrono::seconds(2),
                                   std::bind(&SquareNavClient::send_next_goal, this));
    }

private:
    geometry_msgs::msg::PoseStamped make_pose(double x, double y, double yaw_deg)
    {
        geometry_msgs::msg::PoseStamped pose;
        pose.header.frame_id = "map"; // Nav2 通常使用 map 坐标系
        pose.header.stamp = this->now();
        pose.pose.position.x = x;
        pose.pose.position.y = y;

        tf2::Quaternion q;
        q.setRPY(0, 0, yaw_deg * M_PI / 180.0);
        pose.pose.orientation = tf2::toMsg(q);
        return pose;
    }

    void send_next_goal()
    {
        if (current_waypoint_ >= waypoints_.size())
        {
            RCLCPP_INFO(get_logger(), "=== 矩形导航完成 ===");
            timer_->cancel();
            return;
        }

        auto goal_msg = NavigateToPose::Goal();
        goal_msg.pose = waypoints_[current_waypoint_];

        RCLCPP_INFO(get_logger(), "发送第 %zu 个角点: (%.1f, %.1f)",
                    current_waypoint_ + 1,
                    goal_msg.pose.pose.position.x,
                    goal_msg.pose.pose.position.y);

        auto send_goal_options = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();
        send_goal_options.goal_response_callback =
            std::bind(&SquareNavClient::goal_response_callback, this, std::placeholders::_1);
        send_goal_options.feedback_callback =
            std::bind(&SquareNavClient::feedback_callback, this, std::placeholders::_1, std::placeholders::_2);
        send_goal_options.result_callback =
            std::bind(&SquareNavClient::result_callback, this, std::placeholders::_1);

        action_client_->async_send_goal(goal_msg, send_goal_options);
    }

    void goal_response_callback(GoalHandle::SharedPtr goal_handle)
    {
        if (!goal_handle)
        {
            RCLCPP_ERROR(get_logger(), "目标被 Nav2 拒绝");
            rclcpp::shutdown();
        }
        else
        {
            RCLCPP_INFO(get_logger(), "目标已被 Nav2 接受");
        }
    }

    void feedback_callback(GoalHandle::SharedPtr,
                           const std::shared_ptr<const NavigateToPose::Feedback> feedback)
    {
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
                             "剩余距离: %.2f m", feedback->distance_remaining);
    }

    void result_callback(const GoalHandle::WrappedResult &result)
    {
        if (result.code == rclcpp_action::ResultCode::SUCCEEDED)
        {
            RCLCPP_INFO(get_logger(), "第 %zu 个角点已到达", current_waypoint_ + 1);
            current_waypoint_++;
            send_next_goal(); // 到达后立即发送下一个角点
        }
        else
        {
            RCLCPP_ERROR(get_logger(), "导航失败 (code: %d)", static_cast<int>(result.code));
            timer_->cancel();
        }
    }

    rclcpp_action::Client<NavigateToPose>::SharedPtr action_client_;
    rclcpp::TimerBase::SharedPtr timer_;
    std::vector<geometry_msgs::msg::PoseStamped> waypoints_;
    size_t current_waypoint_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SquareNavClient>());
    rclcpp::shutdown();
    return 0;
}