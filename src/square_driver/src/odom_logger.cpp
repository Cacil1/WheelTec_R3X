#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>

using namespace std::chrono_literals;

class OdomLogger : public rclcpp::Node
{
public:
    OdomLogger() : Node("odom_logger")
    {
        // 订阅/odom话题上的Odometry消息。Odometry消息包含了机器人的位姿（位置 + 姿态）和速度信息
        sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/odom", 10,
            [this](const nav_msgs::msg::Odometry::SharedPtr msg)
            {
                const auto &p = msg->pose.pose.position;
                last_x_ = p.x;
                last_y_ = p.y;
            });
        
        // 定时器每隔1000ms打印一次当前位姿
        timer_ = this->create_wall_timer(1000ms, [this]()
                                         { RCLCPP_INFO(this->get_logger(), "当前位姿: x=%.3f, y=%.3f", last_x_, last_y_); });
    }

private:
    double last_x_ = 0, last_y_ = 0;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<OdomLogger>());
    rclcpp::shutdown();
    return 0;
}