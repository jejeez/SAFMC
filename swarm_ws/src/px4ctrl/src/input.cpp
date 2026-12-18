#include "input.h"

RC_Data_t::RC_Data_t()
{
    rcv_stamp = ros::Time(0);

    last_mode = -1.0;
    last_gear = -1.0;

    // Parameter initilation is very important in RC-Free usage!
    is_hover_mode = true;
    enter_hover_mode = false;
    is_command_mode = true;
    enter_command_mode = false;
    toggle_reboot = false;
    for (int i = 0; i < 4; ++i)
    {
        ch[i] = 0.0;
    }
}

void RC_Data_t::feed(mavros_msgs::msg::RCIn::ConstSharedPtr pMsg)
{
    // ROS 2 port: the original indexes channels[] unchecked, including channels[80] for the
    // reboot switch, which is past the end of the 18-channel RC_CHANNELS array (undefined
    // behaviour: garbage could trigger an FCU reboot). Ignore short messages; read a missing
    // channel as 1000 us (switch low), so the reboot switch is off unless the channel exists.
    if (pMsg->channels.size() < 8)
    {
        ROS_ERROR_THROTTLE(1.0, "[px4ctrl] RC message has only %zu channels (need 8)", pMsg->channels.size());
        return;
    }
    auto chan = [&](size_t i) { return i < pMsg->channels.size() ? (double)pMsg->channels[i] : 1000.0; };

    msg = *pMsg;
    rcv_stamp = ros::Time::now();

    for (int i = 0; i < 4; i++)
    {
        ch[i] = ((double)msg.channels[i] - 1500.0) / 500.0;
        if (ch[i] > DEAD_ZONE)
            ch[i] = (ch[i] - DEAD_ZONE) / (1 - DEAD_ZONE);
        else if (ch[i] < -DEAD_ZONE)
            ch[i] = (ch[i] + DEAD_ZONE) / (1 - DEAD_ZONE);
        else
            ch[i] = 0.0;
    }

    // 2026-11-20: channels from params rc_channel/mode, rc_channel/gear (aeromaze: CH7, CH8 hard-coded).
    // A missing channel reads 1000 us = switch low (manual).
    mode = (chan(mode_idx) - 1000.0) / 1000.0;
    gear = (chan(gear_idx) - 1000.0) / 1000.0;
    reboot_cmd = (chan(80) - 1000.0) / 1000.0;

    check_validity();

    if (!have_init_last_mode)
    {
        have_init_last_mode = true;
        last_mode = mode;
    }
    if (!have_init_last_gear)
    {
        have_init_last_gear = true;
        last_gear = gear;
    }
    if (!have_init_last_reboot_cmd)
    {
        have_init_last_reboot_cmd = true;
        last_reboot_cmd = reboot_cmd;
    }

    // 1
    if (last_mode < API_MODE_THRESHOLD_VALUE && mode > API_MODE_THRESHOLD_VALUE)
        enter_hover_mode = true;
    else
        enter_hover_mode = false;

    if (mode > API_MODE_THRESHOLD_VALUE)
        is_hover_mode = true;
    else
        is_hover_mode = false;

    // 2
    if (is_hover_mode)
    {
        if (last_gear < GEAR_SHIFT_VALUE && gear > GEAR_SHIFT_VALUE)
            enter_command_mode = true;
        else if (gear < GEAR_SHIFT_VALUE)
            enter_command_mode = false;

        if (gear > GEAR_SHIFT_VALUE)
            is_command_mode = true;
        else
            is_command_mode = false;
    }

    // 3
    if (!is_hover_mode && !is_command_mode)
    {
        if (last_reboot_cmd < REBOOT_THRESHOLD_VALUE && reboot_cmd > REBOOT_THRESHOLD_VALUE)
            {toggle_reboot = true;
               // ROS_INFO("ok, reboot cmd received! toggle_reboot = true");
            
            }
        else
            {
            toggle_reboot = false;
            //ROS_INFO("not ok, reboot cmd not received! toggle_reboot = false");
            }
    }
    else
    {
        //ROS_INFO_THROTTLE(1.0, "[RC Status] is_hover_mode: %d, is_command_mode: %d", 
                      //is_hover_mode, is_command_mode);
        //ROS_INFO("not not ok");
        toggle_reboot = false;
    }

    last_mode = mode;
    last_gear = gear;
    last_reboot_cmd = reboot_cmd;

    //std::cout << " rc_data.is_command_mode = " << is_command_mode << std::endl;
}

void RC_Data_t::check_validity()
{
    if (mode >= -1.1 && mode <= 1.1 && gear >= -1.1 && gear <= 1.1)// && reboot_cmd >= -1.1 && reboot_cmd <= 1.1)
    {
        // pass
    }
    else
    {
        ROS_ERROR("RC data validity check fail. mode=%f, gear=%f, reboot_cmd=%f", mode, gear, reboot_cmd);
    }
}

bool RC_Data_t::check_centered()
{
    bool centered = fabs(ch[0]) < 1e-5 && fabs(ch[0]) < 1e-5 && fabs(ch[0]) < 1e-5 && fabs(ch[0]) < 1e-5;
    return centered;
}

Odom_Data_t::Odom_Data_t()
{
    rcv_stamp = ros::Time(0);
    q.setIdentity();
    recv_new_msg = false;
};

void Odom_Data_t::feed(nav_msgs::msg::Odometry::ConstSharedPtr pMsg)
{
    ros::Time now = ros::Time::now();

    msg = *pMsg;
    rcv_stamp = now;
    recv_new_msg = true;

    uav_utils::extract_odometry(pMsg, p, v, q, w);

#define VEL_IN_BODY
#ifdef VEL_IN_BODY /* Set to 1 if the velocity in odom topic is relative to current body frame, not to world frame.*/
    Eigen::Quaternion<double> wRb_q(msg.pose.pose.orientation.w, msg.pose.pose.orientation.x, msg.pose.pose.orientation.y, msg.pose.pose.orientation.z);
    Eigen::Matrix3d wRb = wRb_q.matrix();
    v = wRb * v;

    // static int count = 0;
    // if (count++ % 500 == 0)
    //     ROS_WARN("VEL_IN_BODY!!!");
#endif

    // check the frequency
    static int one_min_count = 9999;
    static ros::Time last_clear_count_time = ros::Time(0.0);
    if ( (now - last_clear_count_time).toSec() > 1.0 )
    {
        if ( one_min_count < 90 )
        {
            ROS_WARN("ODOM frequency seems lower than 90Hz, which is too low!");
        }
        one_min_count = 0;
        last_clear_count_time = now;
    }
    one_min_count ++;
}

Imu_Data_t::Imu_Data_t()
{
    rcv_stamp = ros::Time(0);
}

void Imu_Data_t::feed(sensor_msgs::msg::Imu::ConstSharedPtr pMsg)
{
    ros::Time now = ros::Time::now();

    msg = *pMsg;
    rcv_stamp = now;

    w(0) = msg.angular_velocity.x;
    w(1) = msg.angular_velocity.y;
    w(2) = msg.angular_velocity.z;

    a(0) = msg.linear_acceleration.x;
    a(1) = msg.linear_acceleration.y;
    a(2) = msg.linear_acceleration.z;

    q.x() = msg.orientation.x;
    q.y() = msg.orientation.y;
    q.z() = msg.orientation.z;
    q.w() = msg.orientation.w;

    // check the frequency
    static int one_min_count = 9999;
    static ros::Time last_clear_count_time = ros::Time(0.0);
    if ( (now - last_clear_count_time).toSec() > 1.0 )
    {
        if ( one_min_count < 100 )
        {
            ROS_WARN("IMU frequency seems lower than 100Hz, which is too low!");
        }
        one_min_count = 0;
        last_clear_count_time = now;
    }
    one_min_count ++;
}

State_Data_t::State_Data_t()
{
    rcv_stamp = ros::Time(0);
}

void State_Data_t::feed(mavros_msgs::msg::State::ConstSharedPtr pMsg)
{

    current_state = *pMsg;
    rcv_stamp = ros::Time::now(); // 2026-11-23 offboard latch
}

ExtendedState_Data_t::ExtendedState_Data_t()
{
}

void ExtendedState_Data_t::feed(mavros_msgs::msg::ExtendedState::ConstSharedPtr pMsg)
{
    current_extended_state = *pMsg;
}

EstimatorStatus_Data_t::EstimatorStatus_Data_t()
{
    rcv_stamp = ros::Time(0);
}

void EstimatorStatus_Data_t::feed(mavros_msgs::msg::EstimatorStatus::ConstSharedPtr pMsg)
{
    msg = *pMsg;
    rcv_stamp = ros::Time::now();
}

Command_Data_t::Command_Data_t()
{
    rcv_stamp = ros::Time(0);
}

void Command_Data_t::feed(quadrotor_msgs::msg::PositionCommand::ConstSharedPtr pMsg)
{

    msg = *pMsg;
    rcv_stamp = msg.header.stamp;//ros::Time::now();
 

    p(0) = msg.position.x;
    p(1) = msg.position.y;
    p(2) = msg.position.z;

    v(0) = msg.velocity.x;
    v(1) = msg.velocity.y;
    v(2) = msg.velocity.z;

    a(0) = msg.acceleration.x;
    a(1) = msg.acceleration.y;
    a(2) = msg.acceleration.z;

    j(0) = msg.jerk.x;
    j(1) = msg.jerk.y;
    j(2) = msg.jerk.z;

    // std::cout << "j1=" << j.transpose() << std::endl;

    yaw = uav_utils::normalize_angle(msg.yaw);
    yaw_rate = msg.yaw_dot;
}

Battery_Data_t::Battery_Data_t()
{
    rcv_stamp = ros::Time(0);
}

void Battery_Data_t::feed(sensor_msgs::msg::BatteryState::ConstSharedPtr pMsg)
{

    msg = *pMsg;
    rcv_stamp = ros::Time::now();

    double voltage = 0;
    for (size_t i = 0; i < pMsg->cell_voltage.size(); ++i)
    {
        voltage += pMsg->cell_voltage[i];
    }
    //volt = 0.8 * volt + 0.2 * voltage; // Naive LPF, cell_voltage has a higher frequency
    
    volt = 0.8 * volt + 0.2 * pMsg->voltage; // Naive LPF
    percentage = pMsg->percentage;
    //volt = percentage * 25.2;
 
    static ros::Time last_print_t = ros::Time(0);
    if (percentage > 0.05)
    {
        if ((rcv_stamp - last_print_t).toSec() > 5)
        {
            //ROS_INFO("[px4ctrl] Voltage=%.3f, percentage=%.3f", volt, percentage);
            ROS_INFO("\033[1;32m[px4ctrl] Voltage=%.3f, percentage=%.3f\033[0m", volt, percentage);
            last_print_t = rcv_stamp;
        }
    }
    else
    {
        if ((rcv_stamp - last_print_t).toSec() > 1)
        {
            ROS_ERROR("[px4ctrl] Dangerous! voltage=%.3f, percentage=%.3f", volt, percentage);
            last_print_t = rcv_stamp;
        }
    }
}

Takeoff_Land_Data_t::Takeoff_Land_Data_t()
{
    rcv_stamp = ros::Time(0);
}

void Takeoff_Land_Data_t::feed(quadrotor_msgs::msg::TakeoffLand::ConstSharedPtr pMsg)
{

    msg = *pMsg;
    rcv_stamp = ros::Time::now();

    triggered = true;
    takeoff_land_cmd = pMsg->takeoff_land_cmd;
}

Camera_Data_t::Camera_Data_t()
{
    rcv_stamp = ros::Time(0);
    last_check_time = ros::Time(0);
    one_sec_count = 0;
}

void Camera_Data_t::feed(sensor_msgs::msg::Image::ConstSharedPtr pMsg)
{
    rcv_stamp = ros::Time::now();
    one_sec_count++;
}

void Camera_Data_t::check_frequency()
{
    ros::Time now = ros::Time::now();
    if (last_check_time.toSec() < 1.0)
    {
        // first call, just initialize
        last_check_time = now;
        one_sec_count = 0;
        return;
    }
    double dt = (now - last_check_time).toSec();
    if (dt > 1.0)
    {
        double hz = (double)one_sec_count / dt;
        if (hz < 2.0)
        {
            ROS_WARN("\033[1;33m[px4ctrl] USB camera frequency is %.1fHz (< 2Hz), check cable connection!\033[0m", hz);
        }
        one_sec_count = 0;
        last_check_time = now;
    }
}
