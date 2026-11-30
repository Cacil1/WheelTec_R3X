#pragma once

#include <algorithm>
#include <cmath>

#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"

double yaw_from_quat(const geometry_msgs::msg::Quaternion &q);
double angle_wrap(double a);
double deg2rad(double d);
double rad2deg(double r);