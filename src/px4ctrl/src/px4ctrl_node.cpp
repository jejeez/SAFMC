#include <ros/ros.h>
#include "PX4CtrlFSM.h"
#include <signal.h>

void mySigintHandler(int sig)
{
    ROS_INFO("[PX4Ctrl] exit...");
    ros::shutdown();
}

int main(int argc, char *argv[])
{
    ros::init(argc, argv, "px4ctrl");
    ros::NodeHandle nh("~");

    signal(SIGINT, mySigintHandler);
    ros::Duration(1.0).sleep();

    Parameter_t param;
    param.config_from_ros_handle(nh);

    Controller controller(param);
    PX4CtrlFSM fsm(param, controller);

    // The flight box (fence.h). A missing setting stops px4ctrl: it must not fly unfenced by mistake.
    {
        bool enable = false;
        double sx, sy, ox, oy, margin;
        if (!ros::param::get("/safmc/fence/enable", enable))
        {
            ROS_FATAL("[fence] /safmc/fence/enable is not set (run_ctrl.launch loads fsm_safmc.yaml)");
            return 1;
        }
        if (enable)
        {
            if (!(ros::param::get("/safmc/grid/size_x", sx) && ros::param::get("/safmc/grid/size_y", sy) &&
                  ros::param::get("/safmc/grid/origin_x", ox) && ros::param::get("/safmc/grid/origin_y", oy) &&
                  ros::param::get("/safmc/fence/margin", margin)))
            {
                ROS_FATAL("[fence] /safmc/grid or /safmc/fence/margin is missing");
                return 1;
            }
            fsm.fence.enabled = true;
            fsm.fence.x_min = ox + margin;
            fsm.fence.x_max = ox + sx - margin;
            fsm.fence.y_min = oy + margin;
            fsm.fence.y_max = oy + sy - margin;
            // The start spot (map origin) must be inside: the drone takes off there.
            if (!(fsm.fence.x_min < 0 && fsm.fence.x_max > 0 && fsm.fence.y_min < 0 && fsm.fence.y_max > 0))
            {
                ROS_FATAL("[fence] the box does not contain the start spot (check grid and fence/margin)");
                return 1;
            }
            ROS_INFO("[fence] ON: x %.2f .. %.2f, y %.2f .. %.2f m", fsm.fence.x_min, fsm.fence.x_max,
                     fsm.fence.y_min, fsm.fence.y_max);
        }
        else
            ROS_WARN("[fence] OFF (fence/enable is false)");
    }

    ros::Subscriber state_sub =
        nh.subscribe<mavros_msgs::State>("/mavros/state",
                                         10,
                                         boost::bind(&State_Data_t::feed, &fsm.state_data, _1));

    ros::Subscriber extended_state_sub =
        nh.subscribe<mavros_msgs::ExtendedState>("/mavros/extended_state",
                                                 10,
                                                 boost::bind(&ExtendedState_Data_t::feed, &fsm.extended_state_data, _1));

    ros::Subscriber odom_sub =
        nh.subscribe<nav_msgs::Odometry>("odom",
                                         100,
                                         boost::bind(&Odom_Data_t::feed, &fsm.odom_data, _1),
                                         ros::VoidConstPtr(),
                                         ros::TransportHints().tcpNoDelay());

    ros::Subscriber px4_odom_sub =
        nh.subscribe<nav_msgs::Odometry>("/mavros/local_position/odom",
                                     100,
                                     boost::bind(&Odom_Data_t::feed, &fsm.px4_odom_data, _1),
                                     ros::VoidConstPtr(),
                                     ros::TransportHints().tcpNoDelay());

    ros::Subscriber cmd_sub =
        nh.subscribe<quadrotor_msgs::PositionCommand>("cmd",
                                                      100,
                                                      boost::bind(&Command_Data_t::feed, &fsm.cmd_data, _1),
                                                      ros::VoidConstPtr(),
                                                      ros::TransportHints().tcpNoDelay());

    ros::Subscriber imu_sub =
        nh.subscribe<sensor_msgs::Imu>("/mavros/imu/data", // Note: do NOT change it to /mavros/imu/data_raw !!!
                                       100,
                                       boost::bind(&Imu_Data_t::feed, &fsm.imu_data, _1),
                                       ros::VoidConstPtr(),
                                       ros::TransportHints().tcpNoDelay());

    ros::Subscriber rc_sub;
    if (!param.takeoff_land.no_RC) // mavros will still publish wrong rc messages although no RC is connected
    {
        rc_sub = nh.subscribe<mavros_msgs::RCIn>("/mavros/rc/in",
                                                 10,
                                                 boost::bind(&RC_Data_t::feed, &fsm.rc_data, _1));
    }

    ros::Subscriber bat_sub =
        nh.subscribe<sensor_msgs::BatteryState>("/mavros/battery",
                                                100,
                                                boost::bind(&Battery_Data_t::feed, &fsm.bat_data, _1),
                                                ros::VoidConstPtr(),
                                                ros::TransportHints().tcpNoDelay());

    ros::Subscriber takeoff_land_sub =
        nh.subscribe<quadrotor_msgs::TakeoffLand>("takeoff_land",
                                                  100,
                                                  boost::bind(&Takeoff_Land_Data_t::feed, &fsm.takeoff_land_data, _1),
                                                  ros::VoidConstPtr(),
                                                  ros::TransportHints().tcpNoDelay());

    ros::Subscriber camera_sub =
        nh.subscribe<sensor_msgs::Image>("/usb_cam/image_raw",
                                         10,
                                         boost::bind(&Camera_Data_t::feed, &fsm.camera_data, _1));
    // The camera-frequency check only makes sense when a ROS camera node publishes
    // /usb_cam/image_raw. cam.sh now records the camera with gstreamer, outside ROS, so the
    // check would warn "USB camera frequency is 0.0Hz" every second. ctrl_param_fpv.yaml:
    // check_camera_frequency (default false).
    bool check_camera_frequency = false;
    nh.param("check_camera_frequency", check_camera_frequency, false);

    fsm.ctrl_FCU_pub = nh.advertise<mavros_msgs::AttitudeTarget>("/mavros/setpoint_raw/attitude", 10);
    fsm.traj_start_trigger_pub = nh.advertise<geometry_msgs::PoseStamped>("/traj_start_trigger", 10);

    fsm.debug_pub = nh.advertise<quadrotor_msgs::Px4ctrlDebug>("/debugPx4ctrl", 10); // debug
    fsm.debug_position_cmd_pub = nh.advertise<geometry_msgs::PoseStamped>("/debug_position_cmd", 10); // PoseStamped

    fsm.set_FCU_mode_srv = nh.serviceClient<mavros_msgs::SetMode>("/mavros/set_mode");
    fsm.arming_client_srv = nh.serviceClient<mavros_msgs::CommandBool>("/mavros/cmd/arming");
    fsm.reboot_FCU_srv = nh.serviceClient<mavros_msgs::CommandLong>("/mavros/cmd/command");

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

    ros::Rate r(param.ctrl_freq_max);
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
