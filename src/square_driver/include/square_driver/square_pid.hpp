#pragma once

#include <chrono>
#include <functional>
#include <optional>
#include <thread>
#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"

using Twist = geometry_msgs::msg::Twist;
using Odometry = nav_msgs::msg::Odometry;
using namespace std::chrono_literals;

enum class State
{
    WAIT_ODOM,
    DRIVE,
    TURN,
    DONE
};

class PID
{
public:
    PID(double kp, double ki, double kd, double i_term_max,
        double out_min, double out_max)
        : kp_(kp), ki_(ki), kd_(kd), i_max_(i_term_max), out_min_(out_min), out_max_(out_max)
    {
    }

    double update(double err, double dt);
    void reset();
    double integral() const;

private:
    double kp_, ki_, kd_;
    double i_max_, out_min_, out_max_;
    double integral_ = 0.0, prev_err_ = 0.0, out_prev_ = 0.0;
};

class SquareDriverPID : public rclcpp::Node
{
public:
    SquareDriverPID();
    void emergency_stop();

private:
    void publish_cmd(double vx, double wz);
    void stop();
    double loop_dt();
    void control_loop();
    void enter_drive();
    void enter_turn();
    void step_drive(double dt);
    void step_turn(double dt);

    void finish_or_next();

    // ---------- 成员 ----------
    rclcpp::Publisher<Twist>::SharedPtr cmd_pub_;
    rclcpp::Subscription<Odometry>::SharedPtr odom_sub_;
    rclcpp::TimerBase::SharedPtr timer_;
    State state_ = State::WAIT_ODOM;

    double x_ = 0.0, y_ = 0.0, yaw_ = 0.0;
    bool odom_ready_ = false;
    double start_x_ = 0.0, start_y_ = 0.0, start_yaw_ = 0.0;
    double ref_x_ = 0.0, ref_y_ = 0.0, ref_yaw_ = 0.0;
    double turn_start_yaw_ = 0.0;

    // 原参数
    double edge_len_, v_forward_, w_max_;
    double deadband_turn_, turn_comp_, pos_tol_, slow_zone_, settle_;
    double drive_timeout_, turn_timeout_;

    // ★ PID 参数
    double kp_heading_, ki_heading_, kd_heading_, i_max_heading_;
    double kp_turn_, ki_turn_, kd_turn_, i_max_turn_;

    // ★ 梯形加减速参数
    double a_acc_lin_, a_dec_lin_, w_acc_turn_, w_max_turn_;

    // ★ PID 控制器实例
    std::unique_ptr<PID> heading_pid_;
    std::unique_ptr<PID> turn_pid_;

    // ★ 梯形加减速运行时状态
    double v_prev_ = 0.0, w_prev_ = 0.0;
    rclcpp::Time last_loop_time_{0, 0, RCL_ROS_TIME};

    double turn_target_ = 0.0, turn_traveled_ = 0.0;
    int edge_idx_ = 0;
    std::optional<rclcpp::Time> entered_tol_time_;
    rclcpp::Time drive_deadline_{0, 0, RCL_ROS_TIME};
    rclcpp::Time turn_deadline_{0, 0, RCL_ROS_TIME};
};