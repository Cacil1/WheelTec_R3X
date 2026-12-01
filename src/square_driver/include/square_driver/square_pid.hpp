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

    double update(double err, double dt, double fb);
    void reset(double fb0);
    double integral() const;

private:
    double kp_, ki_, kd_;   // P、I、D的系数
    double i_max_, out_min_, out_max_;      // I项的饱和上限，PID输出的最小值和最大值
    double integral_ = 0.0;     // 积分项的历史累积值
    double prev_fb_ = 0.0;      // 上一帧的反馈值，用于计算D项
    double out_prev_ = 0.0;     // 上一帧的PID输出结果，用于dt异常时直接服用上次结果（若直接使用异常值计算会导致D误差极大）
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

    // 当前的实时坐标和偏航角
    double x_ = 0.0;
    double y_ = 0.0;
    double yaw_ = 0.0;

    // 是否获取到第一帧odom数据
    bool odom_ready_ = false;

    // 整个矩形路线的起始坐标和偏航角
    double start_x_ = 0.0;
    double start_y_ = 0.0;
    double start_yaw_ = 0.0;

    // 这一段动作(直线、转弯)的起始坐标和偏航角
    double ref_x_ = 0.0;
    double ref_y_ = 0.0;
    double ref_yaw_ = 0.0;

    // 转向动作开始时的偏航角
    double turn_start_yaw_ = 0.0;

    double edge_len_ = 1.0;      // 正方形每条边长度，单位 m
    double v_forward_ = 0.15;    // 直行目标巡航速度 m/s
    double w_max_ = 0.8;         // 航向PID输出的角速度限幅，rad/s；航向纠偏最大转速
    double deadband_turn_ = 0.008;// 转弯角度死区，rad。误差小于这个值，进入稳定计时区
    double turn_comp_ = 0.005;    // 转弯补偿角，rad；用来抵消惯性过冲/欠转
    double pos_tol_ = 0.02;       // 直行距离容差，m；剩余距离小于它，进入settle稳定计时
    double slow_zone_ = 0.1;      // 减速区距离，m（暂未使用）
    double settle_ = 0.25;        // 稳定等待时间，单位 s；进入死区/容差后，持续稳定这么久才算到位

    // 直线、转弯动作的超时时间
    double drive_timeout_ = 60.0;
    double turn_timeout_ = 15.0;

    // 直线行驶时的pid系数和饱和积分值
    double kp_heading_ = 1.5;
    double ki_heading_ = 0.8;
    double kd_heading_ = 0.05;
    double i_max_heading_ = 0.25;

    // 转弯时的pid系数和饱和积分值
    double kp_turn_ = 2.5;
    double ki_turn_ = 0.5;
    double kd_turn_ = 0.1;
    double i_max_turn_ = 0.3;

    double a_acc_lin_ = 0.10;    // 直线行驶【线加速度】 m/s²
    double a_dec_lin_ = 0.15;    // 直线行驶【线减速度】 m/s²
    double w_acc_turn_ = 0.6;    // 转弯时【角加速度】 rad/s²（暂未使用）
    double w_max_turn_ = 0.8;    // 转弯最大角速度 rad/s（暂未使用）

    // PID 控制器实例
    std::unique_ptr<PID> heading_pid_;
    std::unique_ptr<PID> turn_pid_;

    // 梯形加减速运行时状态
    double v_prev_ = 0.0;       // 上一控制周期输出的线速度 v
    double w_prev_ = 0.0;       // 上一控制周期输出的角速度 w
    rclcpp::Time last_loop_time_{0, 0, RCL_ROS_TIME};       // 上一次 control_loop 执行的时间戳，用来计算 dt

    double turn_target_ = 0.0;  // 转弯目标角度（rad）
    double turn_traveled_ = 0.0;    // 从本次转弯开始，已经转过的累计角度（rad）
    int edge_idx_ = 0;  // 行驶的第n条边
    std::optional<rclcpp::Time> entered_tol_time_;  // 进入容差区的时间戳，用于settle计时
    rclcpp::Time drive_deadline_{0, 0, RCL_ROS_TIME};   // 直行超时截止时间戳
    rclcpp::Time turn_deadline_{0, 0, RCL_ROS_TIME};    // 转弯超时截止时间戳
};