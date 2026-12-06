#include "square_driver/square.hpp"
#include "square_driver/utils.hpp"

SquareDriver::SquareDriver() : Node("square_pid")
{
    cmd_pub_ = create_publisher<Twist>("/cmd_vel", 10);
    odom_sub_ = create_subscription<Odometry>(
        "/odometry/filtered", 10,
        [this](const Odometry::SharedPtr msg)
        {
            x_ = msg->pose.pose.position.x;
            y_ = msg->pose.pose.position.y;
            yaw_ = yaw_from_quat(msg->pose.pose.orientation);
            w_measured_ = msg->twist.twist.angular.z; // <--- 新增：直接获取融合后的角速度
            odom_ready_ = true;
        });

    // 构造两个 PID 控制器
    heading_pid_ = std::make_unique<PID>(kp_heading_, ki_heading_, kd_heading_, i_max_heading_, -w_max_, w_max_);
    turn_pid_ = std::make_unique<PID>(kp_turn_, ki_turn_, kd_turn_, i_max_turn_, -w_max_turn_, w_max_turn_);

    timer_ = create_wall_timer(33ms, std::bind(&SquareDriver::control_loop, this));
    last_loop_time_ = now();
    RCLCPP_INFO(get_logger(), "等待 /odom ...");
}

void SquareDriver::emergency_stop()
{
    RCLCPP_WARN(get_logger(), "Ctrl-C，发布急停指令...");
    geometry_msgs::msg::Twist zero;
    for (int i = 0; i < 10; ++i)
    {
        cmd_pub_->publish(zero);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
}

void SquareDriver::publish_cmd(double vx, double wz)
{
    Twist t;
    t.linear.x = vx;
    t.angular.z = wz;
    cmd_pub_->publish(t);
}
void SquareDriver::stop()
{
    publish_cmd(0.0, 0.0);
}

// 计算两次 control_loop 执行的时间间隔 dt，单位 s
double SquareDriver::loop_dt()
{
    rclcpp::Time t = now();
    double dt = (t - last_loop_time_).seconds();
    last_loop_time_ = t;
    return std::clamp(dt, 1e-4, 0.2); // 防御首帧 / 卡顿
}

// 状态机主循环
void SquareDriver::control_loop()
{
    double dt = loop_dt();

    // 33ms一次循环，大约等于1秒钟一次打印
    static int print_counter = 0;
    if (++print_counter >= 30)
    {
        print_counter = 0;
        RCLCPP_INFO(get_logger(), "当前位姿: x=%.3f, y=%.3f, yaw=%+.1f°", x_, y_, rad2deg(yaw_));
    }

    switch (state_)
    {
    case State::WAIT_ODOM:
        if (odom_ready_)
        {
            // 设置整个矩形路线的起始点
            start_x_ = x_;
            start_y_ = y_;
            start_yaw_ = yaw_;
            RCLCPP_INFO(get_logger(), "odom 就绪，开始正方形");
            enter_drive();
        }
        break;
    case State::DRIVE:
        step_drive(dt);
        break;
    case State::TURN:
        step_turn(dt);
        break;
    case State::DONE:
        stop();
        break;
    }
}

void SquareDriver::enter_drive()
{
    state_ = State::DRIVE;

    // 设置这一段动作的起始坐标和偏航角
    ref_x_ = x_;
    ref_y_ = y_;
    ref_yaw_ = yaw_;

    // 清零进入容差区的时间戳
    entered_tol_time_.reset();

    // 上一控制周期输出的线速度
    v_prev_ = 0.0;

    // PID 积分历史清零
    heading_pid_->reset_imu_ekf();

    // 设置直行超时截止时间戳
    drive_deadline_ = now() + rclcpp::Duration::from_seconds(drive_timeout_);

    RCLCPP_INFO(get_logger(), "--- 第 %d 条边：直行 %.1fm（梯形加减速） ---", edge_idx_ + 1, edge_len_);
}

void SquareDriver::enter_turn()
{
    state_ = State::TURN;

    // 转向动作开始时的偏航角
    turn_start_yaw_ = yaw_;

    // 转向动作的目标角度，这是一个绝对值
    turn_target_ = deg2rad(90.0) + turn_comp_;

    // 从本次转弯开始，已经转过的累计角度（rad）
    turn_traveled_ = 0.0;

    // 进入容差区的时间戳，用于settle计时
    entered_tol_time_.reset();

    // 上一控制周期输出的角速度
    w_prev_ = 0.0;

    // PID积分历史清零
    turn_pid_->reset_imu_ekf();

    // 转向动作截止时间戳
    turn_deadline_ = now() + rclcpp::Duration::from_seconds(turn_timeout_);

    RCLCPP_INFO(get_logger(), "转弯 90.0°");
}

void SquareDriver::step_drive(double dt)
{
    // 计算已经行驶的距离，在世界坐标系下的偏移量
    double dx = x_ - ref_x_;
    double dy = y_ - ref_y_;

    // 小车当前位置，向预设直线轨迹做投影，计算沿着预设航向的前进距离和横向偏差
    double along = dx * std::cos(ref_yaw_) + dy * std::sin(ref_yaw_);
    double lateral = -dx * std::sin(ref_yaw_) + dy * std::cos(ref_yaw_);

    // 计算剩余的纵向距离和航向误差
    double dist_err = edge_len_ - along;
    double heading_err = angle_wrap(ref_yaw_ - yaw_) - std::atan2(lateral, std::max(dist_err, 0.1)); 

    // 到位判定，剩余距离小于 pos_tol_，并且稳定一段时间 settle_ 后，认为到位
    if (dist_err < pos_tol_)
    {
        if (!entered_tol_time_)
        {
            entered_tol_time_ = now();
        }
        else if ((now() - *entered_tol_time_).seconds() >= settle_)
        {
            stop();
            RCLCPP_INFO(get_logger(),
                        "直行完成: 里程 %.3fm, 横偏 %+.3fm, PID积分 %+.3f",
                        along, lateral, heading_pid_->integral());
            enter_turn();
            return;
        }

        // 进入容差区后不再发前进指令，自然减速滑入
        stop();
        return;
    }
    else
    {
        entered_tol_time_.reset();
    }

    // 超时保险
    if (now() > drive_deadline_)
    {
        RCLCPP_WARN(get_logger(), "直行超时！异常停车");
        stop();
        finish_or_next();
        return;
    }

    // 梯形加减速

    // 若以设定的减速度，实现刚好能在终点刹停，对应的当前时刻允许的最大安全速度。
    // 与dist_err有关，距离目标点越近，为了实现上述目标，这个速度就越小
    double v_decel_limit = std::sqrt(2.0 * a_dec_lin_ * std::max(dist_err, 0.0));

    // 上一帧速度+加速度*时间间隔 = 输出速度上限
    double v_accel_limit = v_prev_ + a_acc_lin_ * dt;
    
    // 设定的最大速度，计算出的理论最大速度，以及使其能在终点刹停的最大速度，这三个速度中取最小值
    double v = std::min({v_forward_, v_accel_limit, v_decel_limit});
    v = std::max(v, 0.0); // 不允许倒车
    v_prev_ = v;          // 记录给下一周期

    // PID航向控制
    double w = heading_pid_->update_imu_ekf(heading_err, dt, w_measured_);

    publish_cmd(v, w);
}

void SquareDriver::step_turn(double dt)
{
    // 记录已经转过的角度
    turn_traveled_ = angle_wrap(yaw_ - turn_start_yaw_);

    // 距离目标角度的差值    
    double err = angle_wrap(turn_target_ - turn_traveled_);

    // 到位判定，剩余角度小于 deadband_turn_，并且稳定一段时间 settle_ 后，认为到位
    if (std::abs(err) < deadband_turn_)
    {
        if (!entered_tol_time_)
        {
            entered_tol_time_ = now();
        }
        else if ((now() - *entered_tol_time_).seconds() >= settle_)
        {
            stop();
            RCLCPP_INFO(get_logger(), "转弯完成: 实际 %.2f°, PID积分 %+.3f",
                        rad2deg(turn_traveled_), turn_pid_->integral());
            finish_or_next();
            return;
        }
        stop(); // 死区内保持静止
        return;
    }
    else
    {
        entered_tol_time_.reset();
    }

    // 超时保险
    if (now() > turn_deadline_)
    {
        RCLCPP_WARN(get_logger(), "转弯超时！已转 %.1f°，异常停车",
                    rad2deg(turn_traveled_));
        stop();
        finish_or_next();
        return;
    }

    // PID航向控制
    double w = turn_pid_->update_imu_ekf(err, dt, w_measured_);
    publish_cmd(0.0, w);
}

void SquareDriver::finish_or_next()
{
    edge_idx_++;
    if (edge_idx_ >= 4)
    {
        double ex = x_ - start_x_;
        double ey = y_ - start_y_;
        double eyaw = rad2deg(angle_wrap(yaw_ - start_yaw_));
        RCLCPP_INFO(get_logger(),
                    "=== 正方形完成 === 位置误差 (%+.3f, %+.3f)m = %.1fcm, 朝向误差 %+.2f°",
                    ex, ey, std::hypot(ex, ey) * 100.0, eyaw);
        state_ = State::DONE;
        stop();
    }
    else
    {
        enter_drive();
    }
}

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::executors::SingleThreadedExecutor exec;
    auto node = std::make_shared<SquareDriver>();
    exec.add_node(node);
    exec.spin();
    node->emergency_stop();
    exec.remove_node(node);
    node.reset();
    rclcpp::shutdown();
    return 0;
}
