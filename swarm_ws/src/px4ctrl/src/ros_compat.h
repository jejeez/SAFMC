// ROS 1 -> ROS 2 shim for the px4ctrl port (pi1-swarm, Jazzy).
//
// aeromaze's px4ctrl (planner_ws/src/px4ctrl) uses ros::Time, ros::Duration, ros::ok(),
// ros::spinOnce() and the ROS_* log macros throughout its controller and state machine.
// This header provides just those on top of rclcpp, so controller.cpp / PX4CtrlFSM.cpp stay
// line-for-line comparable with the aeromaze original. Topic/service/param plumbing is real
// rclcpp code in px4ctrl_node.cpp.
#ifndef PX4CTRL_ROS_COMPAT_H
#define PX4CTRL_ROS_COMPAT_H

#include <rclcpp/rclcpp.hpp>
#include <builtin_interfaces/msg/time.hpp>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <sstream>

namespace px4ctrl_compat
{
inline rclcpp::Logger logger() { return rclcpp::get_logger("px4ctrl"); }
// ROS time (== system time unless use_sim_time), same clock rclcpp stamps messages with.
inline rclcpp::Clock &clock()
{
    static rclcpp::Clock c(RCL_ROS_TIME);
    return c;
}
// Set by px4ctrl_node.cpp: the executor ros::spinOnce() drives.
inline rclcpp::Executor *&executor()
{
    static rclcpp::Executor *e = nullptr;
    return e;
}
} // namespace px4ctrl_compat

namespace ros
{
class Duration
{
public:
    double sec{0.0};
    Duration() = default;
    explicit Duration(double s) : sec(s) {}
    double toSec() const { return sec; }
    bool sleep() const
    {
        if (sec > 0) rclcpp::sleep_for(std::chrono::nanoseconds(static_cast<int64_t>(sec * 1e9)));
        return true;
    }
};

class Time
{
public:
    int64_t ns{0};
    Time() = default;
    explicit Time(double s) : ns(static_cast<int64_t>(s * 1e9)) {}
    explicit Time(int s) : ns(static_cast<int64_t>(s) * 1000000000LL) {}
    Time(const builtin_interfaces::msg::Time &t) : ns(static_cast<int64_t>(t.sec) * 1000000000LL + t.nanosec) {}
    operator builtin_interfaces::msg::Time() const
    {
        builtin_interfaces::msg::Time t;
        t.sec = static_cast<int32_t>(ns / 1000000000LL);
        t.nanosec = static_cast<uint32_t>(ns % 1000000000LL);
        return t;
    }
    static Time now()
    {
        Time t;
        t.ns = px4ctrl_compat::clock().now().nanoseconds();
        return t;
    }
    double toSec() const { return static_cast<double>(ns) * 1e-9; }
    Duration operator-(const Time &o) const { return Duration(static_cast<double>(ns - o.ns) * 1e-9); }
    Time operator+(const Duration &d) const
    {
        Time t;
        t.ns = ns + static_cast<int64_t>(d.sec * 1e9);
        return t;
    }
    bool operator<(const Time &o) const { return ns < o.ns; }
    bool operator>(const Time &o) const { return ns > o.ns; }
    bool operator<=(const Time &o) const { return ns <= o.ns; }
    bool operator>=(const Time &o) const { return ns >= o.ns; }
    bool operator==(const Time &o) const { return ns == o.ns; }
    bool operator!=(const Time &o) const { return ns != o.ns; }
};

inline bool ok() { return rclcpp::ok(); }
// ROS 1 spinOnce() runs every queued callback. rclcpp spin_some() takes only ONE message per
// subscription per call, so at a 200 Hz loop any burst of /Odometry_hf or IMU messages would
// queue up and the controller would act on stale data. spin_all() keeps taking until the
// queues are empty (bounded at 4 ms so the 200 Hz loop can't be starved).
inline void spinOnce()
{
    if (px4ctrl_compat::executor()) px4ctrl_compat::executor()->spin_all(std::chrono::milliseconds(4));
}
inline void shutdown() { rclcpp::shutdown(); }
} // namespace ros

#define ROS_DEBUG(...) RCLCPP_DEBUG(px4ctrl_compat::logger(), __VA_ARGS__)
#define ROS_INFO(...) RCLCPP_INFO(px4ctrl_compat::logger(), __VA_ARGS__)
#define ROS_WARN(...) RCLCPP_WARN(px4ctrl_compat::logger(), __VA_ARGS__)
#define ROS_ERROR(...) RCLCPP_ERROR(px4ctrl_compat::logger(), __VA_ARGS__)
#define ROS_INFO_THROTTLE(p, ...) RCLCPP_INFO_THROTTLE(px4ctrl_compat::logger(), px4ctrl_compat::clock(), static_cast<int>((p) * 1000), __VA_ARGS__)
#define ROS_WARN_THROTTLE(p, ...) RCLCPP_WARN_THROTTLE(px4ctrl_compat::logger(), px4ctrl_compat::clock(), static_cast<int>((p) * 1000), __VA_ARGS__)
#define ROS_ERROR_THROTTLE(p, ...) RCLCPP_ERROR_THROTTLE(px4ctrl_compat::logger(), px4ctrl_compat::clock(), static_cast<int>((p) * 1000), __VA_ARGS__)
#define ROS_ERROR_STREAM(x) RCLCPP_ERROR_STREAM(px4ctrl_compat::logger(), x)
#define ROS_BREAK() std::abort()
#define ROS_ASSERT_MSG(cond, ...)                         \
    do                                                    \
    {                                                     \
        if (!(cond))                                      \
        {                                                 \
            RCLCPP_FATAL(px4ctrl_compat::logger(), __VA_ARGS__); \
            std::abort();                                 \
        }                                                 \
    } while (0)

#endif
