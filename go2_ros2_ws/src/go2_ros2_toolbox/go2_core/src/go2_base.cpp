#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <mutex>
#include <cmath>
#include <algorithm>
#include <array>

// For real robot
#include "unitree_api/msg/request.hpp"
#include "common/ros2_sport_client.h"

using namespace std::chrono_literals;

class Go2Base : public rclcpp::Node {
public:
    Go2Base() : Node("go2_base") {
        max_linear_x_ = declare_parameter<double>("max_linear_x", 0.25);
        max_linear_y_ = declare_parameter<double>("max_linear_y", 0.15);
        max_angular_z_ = declare_parameter<double>("max_angular_z", 0.60);
        cmd_timeout_s_ = declare_parameter<double>("cmd_timeout_s", 0.50);
        pose_timeout_s_ = declare_parameter<double>("pose_timeout_s", 0.30);
        max_pose_step_m_ = declare_parameter<double>("max_pose_step_m", 0.20);
        max_yaw_step_rad_ = declare_parameter<double>("max_yaw_step_rad", 0.50);
        reanchor_stable_samples_ = declare_parameter<int>("reanchor_stable_samples", 8);

        // 初始化运动客户端
        sport_client_ = std::make_shared<SportClient>();
        
        // 创建TF广播器
        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
        
        // 订阅机器人位姿
        // Unitree's LiDAR LIO publishes an odometry whose child_frame_id is
        // explicitly base_link.  Use it directly; never integrate SDK command
        // duration or SportModeState.position as navigation odometry.
        pose_sub_ = create_subscription<nav_msgs::msg::Odometry>(
            "/utlidar/robot_odom", rclcpp::SensorDataQoS(),
            [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
                handleLidarOdom(msg);
            });
            
        // 订阅速度命令
        cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
            "/cmd_vel", 10,
            [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
                handleVelocity(msg);
            });
        
        // 创建里程计发布者
        odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("/odom", 10);
        
        // 运动指令发布
        sport_pub_ = create_publisher<unitree_api::msg::Request>("/api/sport/request", 10);

        last_cmd_time_ = this->now();
        last_pose_time_ = this->now();
        watchdog_timer_ = create_wall_timer(50ms, [this]() { commandWatchdog(); });
        RCLCPP_INFO(
            get_logger(),
            "Safety limits: vx=%.2f m/s vy=%.2f m/s wz=%.2f rad/s timeout=%.2f s",
            max_linear_x_, max_linear_y_, max_angular_z_, cmd_timeout_s_);
        RCLCPP_INFO(
            get_logger(),
            "Odometry source: /utlidar/robot_odom (odom -> base_link); "
            "SDK command integration is not used");
    }

private:
    static double yawFromQuaternion(const geometry_msgs::msg::Quaternion & q_msg) {
        tf2::Quaternion q(q_msg.x, q_msg.y, q_msg.z, q_msg.w);
        double roll = 0.0;
        double pitch = 0.0;
        double yaw = 0.0;
        tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
        return yaw;
    }

    static double normalizeAngle(double angle) {
        return std::atan2(std::sin(angle), std::cos(angle));
    }

    // 处理位姿消息
    void handleLidarOdom(const nav_msgs::msg::Odometry::SharedPtr msg) {
        const auto & p = msg->pose.pose.position;
        const auto & q = msg->pose.pose.orientation;
        const double q_norm = std::sqrt(
            q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
            !std::isfinite(q_norm) || q_norm < 0.5 ||
            !std::isfinite(msg->twist.twist.linear.x) ||
            !std::isfinite(msg->twist.twist.linear.y) ||
            !std::isfinite(msg->twist.twist.angular.z)) {
            RCLCPP_ERROR(get_logger(), "Rejected invalid /utlidar/robot_odom");
            stopRobot();
            return;
        }

        const rclcpp::Time now = this->now();
        const double raw_yaw = yawFromQuaternion(q);
        const geometry_msgs::msg::Pose & raw_pose = msg->pose.pose;
        double body_vx = 0.0;
        double body_vy = 0.0;
        double yaw_rate = 0.0;

        if (has_last_raw_pose_) {
            const double raw_dx = raw_pose.position.x - last_raw_pose_.position.x;
            const double raw_dy = raw_pose.position.y - last_raw_pose_.position.y;
            const double planar_step = std::hypot(raw_dx, raw_dy);
            const double yaw_step = normalizeAngle(raw_yaw - last_raw_yaw_);

            // Navigation is planar: body-height/LIO-Z changes must never break
            // odom.  On a real XY/yaw discontinuity, freeze motion and wait for
            // a stable run of raw samples, then re-anchor with a 2-D offset so
            // the published odom remains continuous instead of jumping.
            if (planar_step > max_pose_step_m_ ||
                std::abs(yaw_step) > max_yaw_step_rad_) {
                rejected_pose_count_++;
                reanchor_pending_ = true;
                stable_reanchor_samples_ = 0;
                RCLCPP_ERROR_THROTTLE(
                    get_logger(), *get_clock(), 1000,
                    "LIO planar jump: dxy=%.3f dyaw=%.3f; freezing for re-anchor count=%zu",
                    planar_step, yaw_step, rejected_pose_count_);
                last_raw_pose_ = raw_pose;
                last_raw_yaw_ = raw_yaw;
                stopRobot();
                return;
            }

            if (reanchor_pending_) {
                stable_reanchor_samples_++;
                last_raw_pose_ = raw_pose;
                last_raw_yaw_ = raw_yaw;
                if (stable_reanchor_samples_ < reanchor_stable_samples_) {
                    stopRobot();
                    return;
                }
                const double output_yaw = last_yaw_;
                odom_yaw_offset_ = normalizeAngle(output_yaw - raw_yaw);
                const double c = std::cos(odom_yaw_offset_);
                const double s = std::sin(odom_yaw_offset_);
                odom_offset_x_ = last_pose_.position.x -
                    (c * raw_pose.position.x - s * raw_pose.position.y);
                odom_offset_y_ = last_pose_.position.y -
                    (s * raw_pose.position.x + c * raw_pose.position.y);
                reanchor_pending_ = false;
                stable_reanchor_samples_ = 0;
                RCLCPP_WARN(get_logger(),
                    "LIO stable again; re-anchored odom continuously");
            }

            const double dt = (now - last_pose_time_).seconds();
            if (dt > 0.005 && dt < 0.50) {
                // robot_odom twist is produced by the LiDAR LIO and expressed
                // for base_link. Low-pass only the reported measurement; do
                // not infer travelled distance from the requested SDK speed.
                const double measured_vx = msg->twist.twist.linear.x;
                const double measured_vy = msg->twist.twist.linear.y;
                const double measured_wz = msg->twist.twist.angular.z;
                constexpr double filter_gain = 0.35;
                filtered_vx_ += filter_gain * (measured_vx - filtered_vx_);
                filtered_vy_ += filter_gain * (measured_vy - filtered_vy_);
                filtered_wz_ += filter_gain * (measured_wz - filtered_wz_);
                body_vx = filtered_vx_;
                body_vy = filtered_vy_;
                yaw_rate = filtered_wz_;
            }
        }

        last_raw_pose_ = raw_pose;
        last_raw_yaw_ = raw_yaw;
        has_last_raw_pose_ = true;

        geometry_msgs::msg::Pose body_pose;
        const double c = std::cos(odom_yaw_offset_);
        const double s = std::sin(odom_yaw_offset_);
        body_pose.position.x = c * raw_pose.position.x - s * raw_pose.position.y + odom_offset_x_;
        body_pose.position.y = s * raw_pose.position.x + c * raw_pose.position.y + odom_offset_y_;
        body_pose.position.z = 0.0;
        const double yaw = normalizeAngle(raw_yaw + odom_yaw_offset_);
        body_pose.orientation.x = 0.0;
        body_pose.orientation.y = 0.0;
        body_pose.orientation.z = std::sin(yaw * 0.5);
        body_pose.orientation.w = std::cos(yaw * 0.5);

        last_pose_ = body_pose;
        last_yaw_ = yaw;
        last_pose_time_ = now;
        has_last_pose_ = true;

        // 创建TF变换
        geometry_msgs::msg::TransformStamped t;
        
        // 设置变换的时间戳和坐标系
        t.header.stamp = now;
        t.header.frame_id = "odom";
        t.child_frame_id = "base_link";
        
        // 设置位置
        t.transform.translation.x = body_pose.position.x;
        t.transform.translation.y = body_pose.position.y;
        t.transform.translation.z = body_pose.position.z;
        
        // 设置旋转
        t.transform.rotation = body_pose.orientation;
        
        // 发布变换
        tf_broadcaster_->sendTransform(t);

        // 构造并发布Odometry消息
        nav_msgs::msg::Odometry odom_msg;
        odom_msg.header.stamp = t.header.stamp;
        odom_msg.header.frame_id = t.header.frame_id;
        odom_msg.child_frame_id = t.child_frame_id;
        odom_msg.pose.pose = body_pose;
        odom_msg.pose.covariance[0] = 0.0025;
        odom_msg.pose.covariance[7] = 0.0025;
        odom_msg.pose.covariance[14] = 0.01;
        odom_msg.pose.covariance[35] = 0.0076;
        odom_msg.twist.twist.linear.x = body_vx;
        odom_msg.twist.twist.linear.y = body_vy;
        odom_msg.twist.twist.angular.z = yaw_rate;
        odom_msg.twist.covariance[0] = 0.01;
        odom_msg.twist.covariance[7] = 0.01;
        odom_msg.twist.covariance[35] = 0.02;
        odom_pub_->publish(odom_msg);
    }

    // 处理速度命令
    void handleVelocity(const geometry_msgs::msg::Twist::SharedPtr msg) {
        const double raw_x = msg->linear.x;
        const double raw_y = msg->linear.y;
        const double raw_z = msg->angular.z;
        if (!std::isfinite(raw_x) || !std::isfinite(raw_y) || !std::isfinite(raw_z)) {
            RCLCPP_ERROR(get_logger(), "Rejected non-finite /cmd_vel command");
            stopRobot();
            return;
        }

        const bool nonzero_command =
            std::abs(raw_x) > 1e-6 || std::abs(raw_y) > 1e-6 || std::abs(raw_z) > 1e-6;
        const double pose_age = (this->now() - last_pose_time_).seconds();
        if (nonzero_command && (!has_last_pose_ || pose_age > pose_timeout_s_)) {
            RCLCPP_ERROR_THROTTLE(
                get_logger(), *get_clock(), 1000,
                "Blocked motion: lidar odometry missing or stale (age=%.3f s)", pose_age);
            stopRobot();
            return;
        }

        const double vx = std::max(-max_linear_x_, std::min(raw_x, max_linear_x_));
        const double vy = std::max(-max_linear_y_, std::min(raw_y, max_linear_y_));
        const double wz = std::max(-max_angular_z_, std::min(raw_z, max_angular_z_));
        if (vx != raw_x || vy != raw_y || wz != raw_z) {
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 2000,
                "Clamped /cmd_vel from [%.3f %.3f %.3f] to [%.3f %.3f %.3f]",
                raw_x, raw_y, raw_z, vx, vy, wz);
        }

        unitree_api::msg::Request req;
        sport_client_->Move(req, vx, vy, wz);
        sport_pub_->publish(req);

        last_cmd_time_ = this->now();
        stopped_ = false;
        if (vx == 0.0 && vy == 0.0 && wz == 0.0) {
            stopRobot();
        }
    }

    void commandWatchdog() {
        if (!stopped_ &&
            (!has_last_pose_ || (this->now() - last_pose_time_).seconds() > pose_timeout_s_)) {
            RCLCPP_ERROR(get_logger(), "Lidar odometry timeout; sending StopMove");
            stopRobot();
            return;
        }
        if (!stopped_ && (this->now() - last_cmd_time_).seconds() > cmd_timeout_s_) {
            RCLCPP_WARN(get_logger(), "/cmd_vel timeout; sending StopMove");
            stopRobot();
        }
    }

    // 停止机器人
    void stopRobot() {
        unitree_api::msg::Request req;
        sport_client_->StopMove(req);
        sport_pub_->publish(req);
        stopped_ = true;
    }

    // 成员变量
    std::shared_ptr<SportClient> sport_client_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    
    // ROS接口
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr pose_sub_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
    rclcpp::Publisher<unitree_api::msg::Request>::SharedPtr sport_pub_;
    rclcpp::TimerBase::SharedPtr watchdog_timer_;
    rclcpp::Time last_cmd_time_;
    rclcpp::Time last_pose_time_;
    geometry_msgs::msg::Pose last_pose_;
    geometry_msgs::msg::Pose last_raw_pose_;
    double max_linear_x_{0.25};
    double max_linear_y_{0.15};
    double max_angular_z_{0.60};
    double cmd_timeout_s_{0.50};
    double pose_timeout_s_{0.30};
    double max_pose_step_m_{0.20};
    double max_yaw_step_rad_{0.50};
    double last_yaw_{0.0};
    double last_raw_yaw_{0.0};
    double odom_yaw_offset_{0.0};
    double odom_offset_x_{0.0};
    double odom_offset_y_{0.0};
    double filtered_vx_{0.0};
    double filtered_vy_{0.0};
    double filtered_wz_{0.0};
    size_t rejected_pose_count_{0};
    int reanchor_stable_samples_{8};
    int stable_reanchor_samples_{0};
    bool has_last_pose_{false};
    bool has_last_raw_pose_{false};
    bool reanchor_pending_{false};
    bool stopped_{true};
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<Go2Base>());
    rclcpp::shutdown();
    return 0;
} 
