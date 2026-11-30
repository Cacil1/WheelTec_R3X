#include "square_driver/square_pid.hpp"

double PID::update(double err, double dt)
{
    if (dt < 1e-4)
        return out_prev_; // 防御：dt 异常时沿用上次输出

    // --- P ---
    double p = kp_ * err;

    // --- I：先积分再限幅（简单 anti-windup）---
    integral_ += err * dt;
    integral_ = std::clamp(integral_, -i_max_, i_max_);

    // --- D：对误差求导 ---
    // 生产环境改进方向：改为 -(测量值变化率)/dt 并加一阶低通滤波，
    // 避免"目标突变时 D 项输出尖峰"（derivative kick）
    double d = kd_ * (err - prev_err_) / dt;
    prev_err_ = err;

    double out = p + ki_ * integral_ + d;
    out = std::clamp(out, out_min_, out_max_);
    out_prev_ = out;
    return out;
}

void PID::reset()
{
    integral_ = 0.0;
    prev_err_ = 0.0;
    out_prev_ = 0.0;
}

double PID::integral() const
{
    return integral_;
}