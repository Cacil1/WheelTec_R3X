#include "square_driver/utils.hpp"

// 将Odometry中的四元数姿态，转化成机器人的偏航角yaw
double yaw_from_quat(const geometry_msgs::msg::Quaternion &q)
{
    double siny = 2.0 * (q.w * q.z + q.x * q.y);
    double cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
    return std::atan2(siny, cosy);
}

// 角度归一化到 (-π, π]，处理跨越±180°的跳变
double angle_wrap(double a)
{
    return std::atan2(std::sin(a), std::cos(a));
}

// 角度转弧度
double deg2rad(double d)
{
    return d * M_PI / 180.0;
}

// 弧度转角度
double rad2deg(double r)
{
    return r * 180.0 / M_PI;
}