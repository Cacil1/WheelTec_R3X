#include "square_driver/square_pid.hpp"
#include "square_driver/utils.hpp"

SquareDriverPID::SquareDriverPID() : Node("square_pid")
{
    // ---------- 原有参数 ----------
    edge_len_ = 1.0;
    v_forward_ = 0.15;
    w_max_ = 0.8;
    deadband_turn_ = 0.008;
    turn_comp_ = 0.005;
    pos_tol_ = 0.02;
    slow_zone_ = 0.1; // 注意：有了梯形减速曲线，slow_zone 的
                      // "线性减速"职能已被取代，此参数保留但不再生效
    settle_ = 0.25;
    drive_timeout_ = 60.0;
    turn_timeout_ = 15.0;

    // ---------- ★ 新增 2：PID 参数 ----------
    // 直行航向 PID：输出为角速度 w
    // Kp 沿用原 1.5；Ki 很小（角速度限幅 0.8，积分项最多贡献 0.2 rad/s）
    kp_heading_ = 1.5;
    ki_heading_ = 0.8;
    kd_heading_ = 0.05;
    i_max_heading_ = 0.25; // 积分项最大贡献 0.25 rad/s

    // 转弯 PID：输出为角速度 w
    kp_turn_ = 2.5;
    ki_turn_ = 0.5;
    kd_turn_ = 0.1;
    i_max_turn_ = 0.3;

    // ---------- ★ 新增 3：梯形加减速参数 ----------
    a_acc_lin_ = 0.10; // 直行加速度 m/s²（0→0.15 需 1.5s，平缓起步）
    a_dec_lin_ = 0.15; // 直行减速度 m/s²（决定刹车距离）
    w_acc_turn_ = 0.6; // 转弯角加速度 rad/s²
    w_max_turn_ = 0.8; // 转弯最大角速度（与 w_max_ 分开，便于独立调）

    cmd_pub_ = create_publisher<Twist>("/cmd_vel", 10);
    odom_sub_ = create_subscription<Odometry>(
        "/odom", 10,
        [this](const Odometry::SharedPtr msg)
        {
            x_ = msg->pose.pose.position.x;
            y_ = msg->pose.pose.position.y;
            yaw_ = yaw_from_quat(msg->pose.pose.orientation);
            odom_ready_ = true;
        });

    // 构造两个 PID 控制器
    heading_pid_ = std::make_unique<PID>(
        kp_heading_, ki_heading_, kd_heading_,
        i_max_heading_, -w_max_, w_max_);
    turn_pid_ = std::make_unique<PID>(
        kp_turn_, ki_turn_, kd_turn_,
        i_max_turn_, -w_max_turn_, w_max_turn_);

    timer_ = create_wall_timer(33ms, std::bind(&SquareDriverPID::control_loop, this));
    last_loop_time_ = now(); // ★ 梯形加减速需要真实 dt
    RCLCPP_INFO(get_logger(), "等待 /odom ...");
}

void SquareDriverPID::emergency_stop()
{
    RCLCPP_WARN(get_logger(), "Ctrl-C，发布急停指令...");
    geometry_msgs::msg::Twist zero;
    for (int i = 0; i < 10; ++i)
    {
        cmd_pub_->publish(zero);
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
}

void SquareDriverPID::publish_cmd(double vx, double wz)
{
    Twist t;
    t.linear.x = vx;
    t.angular.z = wz;
    cmd_pub_->publish(t);
}
void SquareDriverPID::stop()
{
    publish_cmd(0.0, 0.0);
}

double SquareDriverPID::loop_dt()
{
    rclcpp::Time t = now();
    double dt = (t - last_loop_time_).seconds();
    last_loop_time_ = t;
    return std::clamp(dt, 1e-4, 0.2); // 防御首帧 / 卡顿
}

void SquareDriverPID::control_loop()
{
    double dt = loop_dt();

    static int print_counter = 0;
    if (++print_counter >= 30)
    {
        print_counter = 0;
        RCLCPP_INFO(get_logger(), "当前位姿: x=%.3f, y=%.3f, yaw=%+.1f°",
                    x_, y_, rad2deg(yaw_));
    }

    switch (state_)
    {
    case State::WAIT_ODOM:
        if (odom_ready_)
        {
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
        publish_cmd(0.0, 0.0);
        break;
    }
}

void SquareDriverPID::enter_drive()
{
    state_ = State::DRIVE;
    ref_x_ = x_;
    ref_y_ = y_;
    ref_yaw_ = yaw_;
    entered_tol_time_.reset();
    // ★ 梯形加减速状态复位
    v_prev_ = 0.0;         // 从静止起步，速度历史清零
    heading_pid_->reset(); // PID 积分历史清零
    drive_deadline_ = now() + rclcpp::Duration::from_seconds(drive_timeout_);
    RCLCPP_INFO(get_logger(), "--- 第 %d 条边：直行 %.1fm（梯形加减速） ---",
                edge_idx_ + 1, edge_len_);
}

void SquareDriverPID::enter_turn()
{
    state_ = State::TURN;
    turn_start_yaw_ = yaw_;
    turn_target_ = deg2rad(90.0) + turn_comp_;
    turn_traveled_ = 0.0;
    entered_tol_time_.reset();
    w_prev_ = 0.0;
    turn_pid_->reset();
    turn_deadline_ = now() + rclcpp::Duration::from_seconds(turn_timeout_);
    RCLCPP_INFO(get_logger(), "转弯 90.0°");
}

void SquareDriverPID::step_drive(double dt)
{
    double dx = x_ - ref_x_;
    double dy = y_ - ref_y_;
    double along = dx * std::cos(ref_yaw_) + dy * std::sin(ref_yaw_);
    double lateral = -dx * std::sin(ref_yaw_) + dy * std::cos(ref_yaw_);
    double dist_err = edge_len_ - along;

    double heading_err = angle_wrap(ref_yaw_ - yaw_) - std::atan2(lateral, std::max(along, 0.05));

    // ---- 到位判定（逻辑不变）----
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
        publish_cmd(0.0, 0.0);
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

    // ---- ★ 梯形加减速：三个限制取最小 ----
    double v_decel_limit = std::sqrt(2.0 * a_dec_lin_ * std::max(dist_err, 0.0));
    double v_accel_limit = v_prev_ + a_acc_lin_ * dt;
    double v = std::min({v_forward_, v_accel_limit, v_decel_limit});
    v = std::max(v, 0.0); // 不允许倒车
    v_prev_ = v;          // 记录给下一周期

    // ---- ★ 完整 PID 航向控制 ----
    double w = heading_pid_->update(heading_err, dt);

    publish_cmd(v, w);

    // 调试观察（可选：太吵可注释）
    // RCLCPP_DEBUG(get_logger(), "v=%.3f w=%+.3f h_err=%+.3f I=%+.3f",
    //              v, w, heading_err, heading_pid_->integral());
}

void SquareDriverPID::step_turn(double dt)
{
    turn_traveled_ = angle_wrap(yaw_ - turn_start_yaw_);
    double err = angle_wrap(turn_target_ - turn_traveled_);

    // ---- 到位判定（逻辑不变）----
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
        publish_cmd(0.0, 0.0); // 死区内保持静止
        return;
    }
    else
    {
        entered_tol_time_.reset();
    }

    if (now() > turn_deadline_)
    {
        RCLCPP_WARN(get_logger(), "转弯超时！已转 %.1f°，异常停车",
                    rad2deg(turn_traveled_));
        stop();
        finish_or_next();
        return;
    }

    // ---- ★ 转弯梯形加减速（角速度版）----
    double w_decel_limit = std::sqrt(2.0 * w_acc_turn_ * std::abs(err));
    double w_accel_limit = std::abs(w_prev_) + w_acc_turn_ * dt;
    double w_abs = std::min({w_max_turn_, w_accel_limit, w_decel_limit});
    double w = (err >= 0 ? w_abs : -w_abs); // 方向跟随误差符号
    // 注：转弯起步从 0 加速，梯形曲线使角速度平滑上升，
    // 不再出现"瞬间给到 kp*err 的角速度"导致的甩头
    w_prev_ = w;

    publish_cmd(0.0, w);
}

void SquareDriverPID::finish_or_next()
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
    auto node = std::make_shared<SquareDriverPID>();
    exec.add_node(node);
    exec.spin();
    node->emergency_stop();
    exec.remove_node(node);
    node.reset();
    rclcpp::shutdown();
    return 0;
}
