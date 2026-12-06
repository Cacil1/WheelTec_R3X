#include "square_driver/pid.hpp"
#include "square_driver/utils.hpp"

double PID::update(double err, double dt, double fb)
{
    if (dt < 1e-4)
        return out_prev_;   // dt太小（时间间隔异常），不更新，沿用上次输出,否则下方算D时，除以dt会导致出现超级大的修正量

    // --- P ---
    double p = kp_ * err;

    // --- I：先积分再限幅 ---
    integral_ += err * dt;      // 积分 = err曲线和时间轴包围的总面积，因此直接乘即可；并且积分是一直累计的，使用+=
    integral_ = std::clamp(integral_, -i_max_, i_max_);     //  抗积分饱和，如果err很大，积分疯狂往上累加，就算后面err反向了，积分存了一大坨，很久才能退下来，因此加上钳位
    double i = ki_ * integral_;

    // --- D：对反馈量求导 ---
    double d = -kd_ * angle_wrap(fb - prev_fb_) / dt;     // 微分：变化量 ÷ 时间 = 变化速率，fb在这里就是速度，就是求dt时间内速度的变化；微分用来抑制误差，因此乘以-kd_
    prev_fb_ = fb;

    // PID总和
    double out = p + i + d;

    // 最终输出限幅，角速度不能超过最大w
    out = std::clamp(out, out_min_, out_max_);
    out_prev_ = out;
    return out;
}

double PID::update_imu_ekf(double err, double dt, double fb)
{
    if (dt < 1e-4)
        return out_prev_; 

    // --- P ---
    double p = kp_ * err;

    // --- I：先积分再限幅 ---
    integral_ += err * dt;      
    integral_ = std::clamp(integral_, -i_max_, i_max_); 
    double i = ki_ * integral_;

    // --- D：直接使用测量到的角速度（fb）做阻尼 ---
    // 注意：这里不再用 (fb - prev_fb_) / dt，不再需要 prev_fb_
    double d = -kd_ * fb; 

    // PID总和
    double out = p + i + d;

    // 最终输出限幅
    out = std::clamp(out, out_min_, out_max_);
    out_prev_ = out;
    return out;
}

void PID::reset(double fb0)
{
    integral_ = 0.0;
    prev_fb_ = fb0;
    out_prev_ = 0.0;
}

void PID::reset_imu_ekf()
{
    integral_ = 0.0;
    out_prev_ = 0.0;
}

double PID::integral() const
{
    return integral_;
}