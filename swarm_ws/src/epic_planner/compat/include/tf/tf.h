// The few tf (ROS 1) helpers EPIC uses, on tf2. Part of the ROS 2 port for pi1-swarm.
#pragma once
#include <geometry_msgs/msg/quaternion.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/utils.h>
namespace tf
{
using Quaternion = tf2::Quaternion;
using Matrix3x3 = tf2::Matrix3x3;
inline void quaternionMsgToTF(const geometry_msgs::msg::Quaternion &m, Quaternion &q) { q = Quaternion(m.x, m.y, m.z, m.w); }
inline double getYaw(const geometry_msgs::msg::Quaternion &m) { return tf2::getYaw(Quaternion(m.x, m.y, m.z, m.w)); }
} // namespace tf
