// ROS 2 (Jazzy) port of aeromaze planner_ws/src/px4ctrl/src/px4ctrl_node.cpp.
// Same topics, same 200 Hz "sleep, handle callbacks, run the FSM" loop as the original.
//   ~/odom -> remapped to /Odometry_hf in the launch file (as aeromaze run_ctrl.launch)
//   ~/cmd  -> remapped to /position_cmd
#include "ros_compat.h"
#include "PX4CtrlFSM.h"
#include <signal.h>

using std::placeholders::_1;

static void mySigintHandler(int)
{
    RCLCPP_INFO(px4ctrl_compat::logger(), "[PX4Ctrl] exit...");
    rclcpp::shutdown();
}

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
    signal(SIGINT, mySigintHandler);
    signal(SIGTERM, mySigintHandler);

    auto nh = std::make_shared<rclcpp::Node>("px4ctrl");
    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(nh);
    px4ctrl_compat::executor() = &exec;

    ros::Duration(1.0).sleep();

    Parameter_t param;
    param.config_from_ros_handle(nh);
    bool check_camera_frequency = nh->declare_parameter<bool>("check_camera_frequency", false);

    Controller controller(param);
    PX4CtrlFSM fsm(param, controller);
    fsm.rc_data.mode_idx = param.rc_channel.mode - 1;
    fsm.rc_data.gear_idx = param.rc_channel.gear - 1;
    RCLCPP_INFO(nh->get_logger(), "[px4ctrl] RC switches: AUTO_HOVER = CH%d, command (CMD_CTRL) = CH%d", param.rc_channel.mode, param.rc_channel.gear);

    // mavros publishes its sensor topics best-effort; a best-effort subscriber also matches
    // reliable publishers (FAST-LIO, the planner), so use it for every high-rate input.
    const auto fast = rclcpp::QoS(100).best_effort();
    const auto slow = rclcpp::QoS(10).best_effort();

    auto state_sub = nh->create_subscription<mavros_msgs::msg::State>(
        "/mavros/state", slow, std::bind(&State_Data_t::feed, &fsm.state_data, _1));
    auto extended_state_sub = nh->create_subscription<mavros_msgs::msg::ExtendedState>(
        "/mavros/extended_state", slow, std::bind(&ExtendedState_Data_t::feed, &fsm.extended_state_data, _1));
    auto odom_sub = nh->create_subscription<nav_msgs::msg::Odometry>(
        "~/odom", fast, std::bind(&Odom_Data_t::feed, &fsm.odom_data, _1));
    auto px4_odom_sub = nh->create_subscription<nav_msgs::msg::Odometry>(
        "/mavros/local_position/odom", fast, std::bind(&Odom_Data_t::feed, &fsm.px4_odom_data, _1));
    // pi2-swarm 2026-12-10: PX4 estimator flags for the FCU-velocity health check (param vel_from_fcu)
    auto est_status_sub = nh->create_subscription<mavros_msgs::msg::EstimatorStatus>(
        "/mavros/estimator_status", slow, std::bind(&EstimatorStatus_Data_t::feed, &fsm.estimator_status_data, _1));
    auto cmd_sub = nh->create_subscription<quadrotor_msgs::msg::PositionCommand>(
        "~/cmd", fast, std::bind(&Command_Data_t::feed, &fsm.cmd_data, _1));
    auto imu_sub = nh->create_subscription<sensor_msgs::msg::Imu>(
        "/mavros/imu/data", fast, // Note: do NOT change it to /mavros/imu/data_raw !!!
        std::bind(&Imu_Data_t::feed, &fsm.imu_data, _1));

    rclcpp::Subscription<mavros_msgs::msg::RCIn>::SharedPtr rc_sub;
    if (!param.takeoff_land.no_RC) // mavros will still publish wrong rc messages although no RC is connected
    {
        rc_sub = nh->create_subscription<mavros_msgs::msg::RCIn>(
            "/mavros/rc/in", slow, std::bind(&RC_Data_t::feed, &fsm.rc_data, _1));
    }

    auto bat_sub = nh->create_subscription<sensor_msgs::msg::BatteryState>(
        "/mavros/battery", fast, std::bind(&Battery_Data_t::feed, &fsm.bat_data, _1));
    // Takeoff/land is a one-shot command: reliable, so it is not dropped.
    auto takeoff_land_sub = nh->create_subscription<quadrotor_msgs::msg::TakeoffLand>(
        "~/takeoff_land", rclcpp::QoS(10), std::bind(&Takeoff_Land_Data_t::feed, &fsm.takeoff_land_data, _1));

    // The camera-frequency check only makes sense when a ROS camera node publishes
    // /usb_cam/image_raw (aeromaze ctrl_param_fpv.yaml: check_camera_frequency false).
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr camera_sub;
    if (check_camera_frequency)
    {
        camera_sub = nh->create_subscription<sensor_msgs::msg::Image>(
            "/usb_cam/image_raw", rclcpp::SensorDataQoS(), std::bind(&Camera_Data_t::feed, &fsm.camera_data, _1));
    }

    fsm.ctrl_FCU_pub = nh->create_publisher<mavros_msgs::msg::AttitudeTarget>("/mavros/setpoint_raw/attitude", 10);
    fsm.traj_start_trigger_pub = nh->create_publisher<geometry_msgs::msg::PoseStamped>("/traj_start_trigger", 10);
    fsm.debug_pub = nh->create_publisher<quadrotor_msgs::msg::Px4ctrlDebug>("/debugPx4ctrl", 10); // debug
    fsm.debug_position_cmd_pub = nh->create_publisher<geometry_msgs::msg::PoseStamped>("/debug_position_cmd", 10);

    fsm.srv_node = std::make_shared<rclcpp::Node>("px4ctrl_srv_client");
    fsm.set_FCU_mode_srv = fsm.srv_node->create_client<mavros_msgs::srv::SetMode>("/mavros/set_mode");
    fsm.arming_client_srv = fsm.srv_node->create_client<mavros_msgs::srv::CommandBool>("/mavros/cmd/arming");
    fsm.reboot_FCU_srv = fsm.srv_node->create_client<mavros_msgs::srv::CommandLong>("/mavros/cmd/command");

    ros::Duration(0.5).sleep();

    if (param.takeoff_land.no_RC)
    {
        ROS_WARN("PX4CTRL] Remote controller disabled, be careful!");
    }
    else
    {
        ROS_INFO("PX4CTRL] Waiting for RC");
        while (ros::ok())
        {
            ros::spinOnce();
            if (fsm.rc_is_received(ros::Time::now()))
            {
                ROS_INFO("[PX4CTRL] RC received.");
                break;
            }
            ros::Duration(0.1).sleep();
        }
    }

    int trials = 0;
    while (ros::ok() && !fsm.state_data.current_state.connected)
    {
        ros::spinOnce();
        ros::Duration(1.0).sleep();
        if (trials++ > 5)
            ROS_ERROR("Unable to connnect to PX4!!!");
    }

    rclcpp::WallRate r(param.ctrl_freq_max);
    while (ros::ok())
    {
        r.sleep();
        ros::spinOnce();
        if (check_camera_frequency)
            fsm.camera_data.check_frequency();
        fsm.process(); // We DO NOT rely on feedback as trigger, since there is no significant performance difference through our test.
    }

    return 0;
}
