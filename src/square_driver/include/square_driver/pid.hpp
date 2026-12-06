#pragma once

class PID
{
public:
    PID(double kp, double ki, double kd, double i_term_max,
        double out_min, double out_max)
        : kp_(kp), ki_(ki), kd_(kd), i_max_(i_term_max), out_min_(out_min), out_max_(out_max)
    {
    }

    double update(double err, double dt, double fb);
    double update_imu_ekf(double err, double dt, double fb);
    void reset(double fb0);
    void reset_imu_ekf();
    double integral() const;

private:
    double kp_, ki_, kd_;   // P、I、D的系数
    double i_max_, out_min_, out_max_;      // I项的饱和上限，PID输出的最小值和最大值
    double integral_ = 0.0;     // 积分项的历史累积值
    double prev_fb_ = 0.0;      // 上一帧的反馈值，用于计算D项
    double out_prev_ = 0.0;     // 上一帧的PID输出结果，用于dt异常时直接服用上次结果（若直接使用异常值计算会导致D误差极大）
};