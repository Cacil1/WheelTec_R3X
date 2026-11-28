#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <chrono>
using namespace std::chrono_literals;

class SquareDriver : public rclcpp::Node
{
public:
    SquareDriver() : Node("square_driver"), state_(0), state_start_(this->now())
    {
        // 向/cmd_vel话题发布Twist类型的消息。Twist是ROS2中描述"速度指令"的标准消息，包含线速度（linear.x/y/z）和角速度（angular.x/y/z）
        pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

        timer_ = this->create_wall_timer(100ms, std::bind(&SquareDriver::tick, this));

        RCLCPP_INFO(this->get_logger(), "正方形行走节点启动");
    }

private:

    //把"走正方形"拆成 8 个步骤循环执行（直行→转弯→直行→转弯→……共 4 边 4 转）
    void tick()
    {
        // 判断是否切换状态：直线2m按0.2m/s需10s，原地90°按0.5rad/s需~3.14s
        double elapsed = (this->now() - state_start_).seconds();
        geometry_msgs::msg::Twist cmd;

        if (state_ % 2 == 0)    //直行
        {
            cmd.linear.x = 0.2;
            if (elapsed > 10.0)
                next_state();
        }
        else    //原地转
        {
            cmd.angular.z = 0.5;
            if (elapsed > 3.14)
                next_state();
        }
        pub_->publish(cmd);
    }

    void next_state()
    {
        state_ = (state_ + 1) % 8; // 4边+4转 = 8个状态，循环
        state_start_ = this->now();
        RCLCPP_INFO(this->get_logger(), "切换到状态 %d", state_);
    }

    int state_;
    rclcpp::Time state_start_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SquareDriver>());
    rclcpp::shutdown();
    return 0;
}
