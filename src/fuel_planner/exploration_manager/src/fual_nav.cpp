#include <ros/ros.h>
#include <visualization_msgs/Marker.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Twist.h>
#include <sensor_msgs/Joy.h>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/CommandLong.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/State.h>
#include <mavros_msgs/PositionTarget.h>
#include <mavros_msgs/RCIn.h>
#include "quadrotor_msgs/PositionCommand.h"
#include <nav_msgs/Odometry.h>
#include <tf/transform_datatypes.h>
#include <tf/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

// 掩码定义：二进制101111000111，对应不使用位置、加速度、加加速度，仅使用VX/VY/VZ/Yaw
#define VELOCITY2D_CONTROL 0b101111000111

// 全局变量定义
visualization_msgs::Marker trackpoint;
ros::Publisher *pubMarkerPointer;
tf::StampedTransform ts; // 无人机当前位置坐标系坐标轴
tf::TransformBroadcaster *tfBroadcasterPointer; // 广播坐标轴指针
unsigned short velocity_mask = VELOCITY2D_CONTROL;
mavros_msgs::PositionTarget current_goal;
mavros_msgs::RCIn rc;
int rc_value, flag = 0, flag1 = 0;
nav_msgs::Odometry position_msg;
geometry_msgs::PoseStamped target_pos;
mavros_msgs::State current_state;

// 修复未完整定义的变量，补充缺失变量
float position_x, position_y, position_z, now_x, now_y, now_yaw, current_yaw;
float ego_pos_x, ego_pos_y, ego_pos_z, ego_vel_x, ego_vel_y, ego_vel_z;
float targetpos_x, targetpos_y; // target_cb中使用的目标位置变量（原代码缺失）
float ego_yaw, ego_yaw_rate;    // ego相关偏航角变量（原代码缺失）
bool receive = false, get_now_pos = false; // 触发轨迹的条件判断
float pi = 3.14159265;

// 无人机状态回调函数：接收mavros状态信息
void state_cb(const mavros_msgs::State::ConstPtr& msg){
    current_state = *msg;
}

// 无人机里程计回调函数：读取位姿、姿态，广播TF变换
void position_cb(const nav_msgs::Odometry::ConstPtr& msg)
{
    position_msg = *msg;
    tf::Quaternion quat;
    tf::quaternionMsgToTF(msg->pose.pose.orientation, quat); // 四元数转换
    double roll, pitch, yaw;
    tf::Matrix3x3(quat).getRPY(roll, pitch, yaw); // 四元数转欧拉角（原代码重复调用，已删除冗余）

    // 填充TF变换信息
    ts.stamp_ = msg->header.stamp;
    ts.frame_id_ = "world";
    ts.child_frame_id_ = "drone_frame";
    ts.setRotation(tf::Quaternion(msg->pose.pose.orientation.x, 
                                  msg->pose.pose.orientation.y, 
                                  msg->pose.pose.orientation.z, 
                                  msg->pose.pose.orientation.w));
    ts.setOrigin(tf::Vector3(msg->pose.pose.position.x, 
                             msg->pose.pose.position.y, 
                             msg->pose.pose.position.z));
    tfBroadcasterPointer->sendTransform(ts);

    // 初始化无人机初始位姿（仅执行一次）
    if (!get_now_pos)
    {
        now_x = position_msg.pose.pose.position.x;
        now_y = position_msg.pose.pose.position.y;
        tf::Quaternion quat;
        tf::quaternionMsgToTF(msg->pose.pose.orientation, quat);
        now_yaw = yaw;
        get_now_pos = true;
    }

    // 更新无人机当前位姿
    position_x = position_msg.pose.pose.position.x;
    position_y = position_msg.pose.pose.position.y;
    position_z = position_msg.pose.pose.position.z;
    current_yaw = yaw;
}

// RViz目标位姿回调函数：读取手动设置的目标点
void target_cb(const geometry_msgs::PoseStamped::ConstPtr& msg)
{
    target_pos = *msg;
    targetpos_x = target_pos.pose.position.x;
    targetpos_y = target_pos.pose.position.y;
}

// EGO轨迹规划回调函数：接收规划的位置、速度、偏航角信息
quadrotor_msgs::PositionCommand ego;
void twist_cb(const quadrotor_msgs::PositionCommand::ConstPtr& msg)
{
    receive = true;
    ego = *msg;
    ego_pos_x = ego.position.x;
    ego_pos_y = ego.position.y;
    ego_pos_z = ego.position.z;
    ego_vel_x = ego.velocity.x;
    ego_vel_y = ego.velocity.y;
    ego_vel_z = ego.velocity.z;
    ego_yaw = ego.yaw;
    ego_yaw_rate = ego.yaw_dot;
}

int main(int argc, char **argv)
{
    // ROS节点初始化
    ros::init(argc, argv, "fual_nav");
    ros::NodeHandle nh;
    // 创建TF广播器
    tf::TransformBroadcaster tfBroadcaster;
    tfBroadcasterPointer = &tfBroadcaster;
    // 绑定可视化Marker发布器指针
    ros::Publisher pubMarker = nh.advertise<visualization_msgs::Marker>("/visualization_marker", 1);
    pubMarkerPointer = &pubMarker;

    // 1. 订阅器初始化
    ros::Subscriber state_sub = nh.subscribe<mavros_msgs::State>("mavros/state", 10, state_cb);
    ros::Subscriber twist_sub = nh.subscribe<quadrotor_msgs::PositionCommand>("/planning/pos_cmd", 10, twist_cb);
    ros::Subscriber target_sub = nh.subscribe<geometry_msgs::PoseStamped>("move_base_simple/goal", 10, target_cb);
    ros::Subscriber position_sub = nh.subscribe<nav_msgs::Odometry>("/mavros/local_position/odom", 10, position_cb);

    // 2. 发布器初始化
    ros::Publisher local_pos_pub = nh.advertise<mavros_msgs::PositionTarget>("/mavros/setpoint_raw/local", 1);

    // 3. 服务客户端初始化
    ros::ServiceClient arming_client = nh.serviceClient<mavros_msgs::CommandBool>("/mavros/cmd/arming");
    ros::ServiceClient command_client = nh.serviceClient<mavros_msgs::CommandLong>("/mavros/cmd/command");
    ros::ServiceClient set_mode_client = nh.serviceClient<mavros_msgs::SetMode>("/mavros/set_mode");

    // 无用变量定义（保留原注释，标注未使用）
    mavros_msgs::SetMode offb_set_mode; // 用不上
    offb_set_mode.request.custom_mode = "OFFBOARD"; // 用不上
    mavros_msgs::CommandBool arm_cmd; // 用不上
    arm_cmd.request.value = true; // 用不上

    // 控制频率：50Hz（高于PX4 OFFBOARD模式要求的30Hz）
    ros::Rate rate(50.0);

    // 预发送控制指令：PX4进入OFFBOARD模式前，需先接收至少100次控制指令
    ROS_INFO("Pre-sending setpoints, preparing for OFFBOARD mode...");
    for(int i = 100; ros::ok() && i > 0; --i)
    {
        current_goal.coordinate_frame = mavros_msgs::PositionTarget::FRAME_LOCAL_NED;
        current_goal.header.stamp = ros::Time::now();
        current_goal.type_mask = velocity_mask;
        local_pos_pub.publish(current_goal);
        ros::spinOnce();
        rate.sleep();
    }

    // 主控制循环：无人机悬停与轨迹跟踪
    ROS_INFO("Entering main control loop...");
    while(ros::ok())
    {
        // 模式1：未接收轨迹规划指令，保持1米高度悬停
        if(!receive) 
        {
            current_goal.coordinate_frame = mavros_msgs::PositionTarget::FRAME_LOCAL_NED;
            current_goal.header.stamp = ros::Time::now();
            current_goal.type_mask = velocity_mask;
            // 速度闭环：偏差比例控制，维持初始位置和1米高度
            current_goal.velocity.x = (now_x - position_x) * 1.0;
            current_goal.velocity.y = (now_y - position_y) * 1.0;
            current_goal.velocity.z = (1.0 - position_z) * 1.0;
            current_goal.yaw = now_yaw;
            ROS_INFO_THROTTLE(1.0, "No trajectory received, hovering | Alt: %.2f m", position_z);
            local_pos_pub.publish(current_goal);
            ros::spinOnce();
            rate.sleep();
        }
        // 模式2：接收轨迹规划指令，执行EGO轨迹跟踪
        else if(receive)
        {
            float yaw_error = ego_yaw - current_yaw;
            // 角度归一化到[-pi, pi]
            yaw_error = atan2(sin(yaw_error), cos(yaw_error));
            
            current_goal.coordinate_frame = mavros_msgs::PositionTarget::FRAME_LOCAL_NED;
            current_goal.header.stamp = ros::Time::now();
            current_goal.header.frame_id = "world";
            current_goal.type_mask = velocity_mask;
            // 复合速度控制：规划速度+位置偏差修正，提高跟踪精度
            current_goal.velocity.x = 0.5 * ego_vel_x + (ego_pos_x - position_x) * 1.0;
            current_goal.velocity.y = 0.5 * ego_vel_y + (ego_pos_y - position_y) * 1.0;
            current_goal.velocity.z = (ego_pos_z - position_z) * 1.0;
            current_goal.yaw = ego_yaw;
            
            // 打印跟踪信息（节流输出，避免刷屏）
            ROS_INFO_THROTTLE(0.5, "Tracking EGO trajectory | v_plan: (%.2f, %.2f, %.2f) | pos_err: (%.2f, %.2f, %.2f)",
                              ego_vel_x, ego_vel_y, ego_vel_z,
                              ego_pos_x - position_x, ego_pos_y - position_y, ego_pos_z - position_z);
        }

        // 发布控制指令
        local_pos_pub.publish(current_goal);
        // 处理回调函数
        ros::spinOnce();
        // 维持控制频率
        rate.sleep();
    }

    return 0;
}