#include <cmath>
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

// ---------- 数学辅助 ----------
static double yaw_from_quat(const geometry_msgs::msg::Quaternion & q)
{
  // yaw = atan2(2(wz+xy), 1-2(y²+z²))
  double siny = 2.0 * (q.w * q.z + q.x * q.y);
  double cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
  return std::atan2(siny, cosy);
}

static double angle_wrap(double a)
{
  // 归一化到 (-π, π]，处理跨越±180°的跳变
  return std::atan2(std::sin(a), std::cos(a));
}

static double deg2rad(double d) { return d * M_PI / 180.0; }
static double rad2deg(double r) { return r * 180.0 / M_PI; }

class SquareDriver : public rclcpp::Node
{
public:
  SquareDriver()
  : Node("square_driver_closed")
  {
    // ---------- 可调参数（与Python版一致） ----------
    edge_len_       = 1.0;    // 边长 m
    v_forward_      = 0.15;   // 直行速度 m/s
    w_max_          = 0.8;    // 最大角速度 rad/s
    kp_turn_        = 2.5;    // 转弯P增益
    kp_heading_     = 1.5;    // 直行航向修正P增益
    deadband_turn_  = 0.008;  // 转弯死区 rad ≈ 0.46°
    turn_comp_      = 0.005;  // 死区截断补偿 ≈ 0.29°
    pos_tol_        = 0.02;   // 直行到点容差 m
    slow_zone_      = 0.1;    // 直行临近减速带 m
    settle_         = 0.25;   // 到位保持时间 s
    drive_timeout_  = 60.0;   // 直行超时保险 s
    turn_timeout_   = 15.0;   // 转弯超时保险 s

    cmd_pub_ = create_publisher<Twist>("/cmd_vel", 10);

    odom_sub_ = create_subscription<Odometry>(
      "/odom", 10,
      [this](const Odometry::SharedPtr msg) {
        x_ = msg->pose.pose.position.x;
        y_ = msg->pose.pose.position.y;
        yaw_ = yaw_from_quat(msg->pose.pose.orientation);
        odom_ready_ = true;
      });

    // 30Hz 控制循环 —— timer回调里做判断和发布，不阻塞
    timer_ = create_wall_timer(
      33ms, std::bind(&SquareDriver::control_loop, this));

    RCLCPP_INFO(get_logger(), "等待 /odom ...");
  }

  // Ctrl-C兜底：连发零指令，防止DiffDrive保持最后的运动指令
  void emergency_stop()
  {
    geometry_msgs::msg::Twist zero;
    for (int i = 0; i < 10; ++i) {
      cmd_pub_->publish(zero);
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  }

private:
  enum class State { WAIT_ODOM, DRIVE, TURN, DONE };

  // ================= 基础动作 =================
  void publish_cmd(double vx, double wz)
  {
    Twist t;
    t.linear.x = vx;
    t.angular.z = wz;
    cmd_pub_->publish(t);
  }

  void stop()
  {
    for (int i = 0; i < 5; ++i) {
      publish_cmd(0.0, 0.0);
    }
  }

  // ================= 主控制循环（状态机） =================
  void control_loop()
  {
    switch (state_) {
      case State::WAIT_ODOM:
        if (odom_ready_) {
          start_x_ = x_;
          start_y_ = y_;
          start_yaw_ = yaw_;
          RCLCPP_INFO(get_logger(), "odom 就绪，开始正方形");
          enter_drive();          // 内部会切 state_ = DRIVE
        }
        break;

      case State::DRIVE:
        step_drive();
        break;

      case State::TURN:
        step_turn();
        break;

      case State::DONE:
        break;   // 已停车，什么都不做
    }
  }

  // ================= 状态进入函数（自含状态切换） =================
  void enter_drive()
  {
    state_ = State::DRIVE;        // 进入动作即切换状态
    ref_x_ = x_;
    ref_y_ = y_;
    ref_yaw_ = yaw_;
    entered_tol_time_.reset();
    drive_deadline_ = now() + rclcpp::Duration::from_seconds(drive_timeout_);
    RCLCPP_INFO(get_logger(), "--- 第 %d 条边：直行 %.1fm ---",
      edge_idx_ + 1, edge_len_);
  }

  void enter_turn()
  {
    state_ = State::TURN;         // 进入动作即切换状态
    turn_start_yaw_ = yaw_;
    turn_target_ = deg2rad(90.0) + turn_comp_;   // 死区截断补偿
    turn_traveled_ = 0.0;
    entered_tol_time_.reset();
    turn_deadline_ = now() + rclcpp::Duration::from_seconds(turn_timeout_);
    RCLCPP_INFO(get_logger(), "转弯 90.0°");
  }

  // ================= 直行（闭环） =================
  void step_drive()
  {
    double dx = x_ - ref_x_;
    double dy = y_ - ref_y_;
    // 沿行进方向投影（累计里程）和横向偏移
    double along   = dx * std::cos(ref_yaw_) + dy * std::sin(ref_yaw_);
    double lateral = -dx * std::sin(ref_yaw_) + dy * std::cos(ref_yaw_);

    double dist_err = edge_len_ - along;

    // 航向误差：保持起始航向 + 横偏几何反馈
    double heading_err = angle_wrap(ref_yaw_ - yaw_)
                       - std::atan2(lateral, std::max(along, 0.05));

    // 到位判定：进入容差且保持 settle_ 秒
    if (dist_err < pos_tol_) {
      if (!entered_tol_time_) {
        entered_tol_time_ = now();
      } else if ((now() - *entered_tol_time_).seconds() >= settle_) {
        stop();
        RCLCPP_INFO(get_logger(),
          "直行完成: 里程 %.3fm, 横偏 %+.3fm, 终点(%.3f, %.3f)",
          along, lateral, x_, y_);
        enter_turn();
        return;
      }
    } else {
      entered_tol_time_.reset();
    }

    // 超时保险
    if (now() > drive_deadline_) {
      RCLCPP_WARN(get_logger(), "直行超时！异常停车");
      stop();
      finish_or_next();
      return;
    }

    // 临近减速：减速带内线性降速，最低10%，消除惯性过冲
    double v = v_forward_ * std::clamp(dist_err / slow_zone_, 0.1, 1.0);
    double w = std::clamp(kp_heading_ * heading_err, -w_max_, w_max_);
    publish_cmd(v, w);
  }

  // ================= 转弯（闭环） =================
  void step_turn()
  {
    turn_traveled_ = angle_wrap(yaw_ - turn_start_yaw_);
    double err = angle_wrap(turn_target_ - turn_traveled_);

    // 到位判定：进入死区且保持 settle_ 秒
    if (std::abs(err) < deadband_turn_) {
      if (!entered_tol_time_) {
        entered_tol_time_ = now();
      } else if ((now() - *entered_tol_time_).seconds() >= settle_) {
        stop();
        RCLCPP_INFO(get_logger(), "转弯完成: 实际 %.2f°",
          rad2deg(turn_traveled_));
        finish_or_next();
        return;
      }
    } else {
      entered_tol_time_.reset();
    }

    // 超时保险
    if (now() > turn_deadline_) {
      RCLCPP_WARN(get_logger(), "转弯超时！已转 %.1f°，异常停车",
        rad2deg(turn_traveled_));
      stop();
      finish_or_next();
      return;
    }

    double w = std::clamp(kp_turn_ * err, -w_max_, w_max_);
    publish_cmd(0.0, w);
  }

  // ================= 状态推进 =================
  void finish_or_next()
  {
    edge_idx_++;
    if (edge_idx_ >= 4) {
      double ex = x_ - start_x_;
      double ey = y_ - start_y_;
      double eyaw = rad2deg(angle_wrap(yaw_ - start_yaw_));
      RCLCPP_INFO(get_logger(),
        "=== 正方形完成 === 位置误差 (%+.3f, %+.3f)m = %.1fcm, 朝向误差 %+.2f°",
        ex, ey, std::hypot(ex, ey) * 100.0, eyaw);
      state_ = State::DONE;
      stop();
    } else {
      enter_drive();            // 状态切换在enter_drive内部完成
    }
  }

  // ---------- 成员 ----------
  rclcpp::Publisher<Twist>::SharedPtr cmd_pub_;
  rclcpp::Subscription<Odometry>::SharedPtr odom_sub_;
  rclcpp::TimerBase::SharedPtr timer_;

  State state_ = State::WAIT_ODOM;

  // odom 实时状态
  double x_ = 0.0, y_ = 0.0, yaw_ = 0.0;
  bool odom_ready_ = false;

  // 基准（起步时锁定）
  double start_x_ = 0.0, start_y_ = 0.0, start_yaw_ = 0.0;
  double ref_x_ = 0.0, ref_y_ = 0.0, ref_yaw_ = 0.0;
  double turn_start_yaw_ = 0.0;

  // 控制参数
  double edge_len_, v_forward_, w_max_, kp_turn_, kp_heading_;
  double deadband_turn_, turn_comp_, pos_tol_, slow_zone_, settle_;
  double drive_timeout_, turn_timeout_;
  double turn_target_ = 0.0, turn_traveled_ = 0.0;
  int edge_idx_ = 0;

  // 到位保持计时
  std::optional<rclcpp::Time> entered_tol_time_;

  // 超时保险deadline
  rclcpp::Time drive_deadline_{0, 0, RCL_ROS_TIME};
  rclcpp::Time turn_deadline_{0, 0, RCL_ROS_TIME};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::executors::SingleThreadedExecutor exec;
  auto node = std::make_shared<SquareDriver>();
  exec.add_node(node);
  exec.spin();                 // Ctrl-C 退出
  node->emergency_stop();      // 节点还活着，立刻清零指令（兜底）
  exec.remove_node(node);
  node.reset();
  rclcpp::shutdown();
  return 0;
}
