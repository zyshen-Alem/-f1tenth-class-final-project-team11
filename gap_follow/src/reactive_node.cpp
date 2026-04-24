#include "rclcpp/rclcpp.hpp"
#include <string>
#include <vector>
#include "sensor_msgs/msg/laser_scan.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "ackermann_msgs/msg/ackermann_drive_stamped.hpp"
/// include needed ROS msg type headers and libraries

class ReactiveFollowGap : public rclcpp::Node {

public:
    ReactiveFollowGap() : Node("reactive_node")
    {
        /// create ROS subscribers and publishers
        lidar_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            lidarscan_topic, 10,
            std::bind(&ReactiveFollowGap::lidar_callback, this, std::placeholders::_1));
        
        pid_sub_ = this->create_subscription<ackermann_msgs::msg::AckermannDriveStamped>(
            pid_topic, 10,
            std::bind(&ReactiveFollowGap::pid_callback, this, std::placeholders::_1));
        
        ftg_sub_ = this->create_subscription<ackermann_msgs::msg::AckermannDriveStamped>(
            ftg_topic, 10,
            std::bind(&ReactiveFollowGap::ftg_callback, this, std::placeholders::_1));
        
        drive_pub_ = this->create_publisher<ackermann_msgs::msg::AckermannDriveStamped>(
            drive_topic, 10);
        
    }

private:
    std::string lidarscan_topic = "/scan";
    std::string drive_topic = "/drive";

    std::string pid_topic = "/drive_pid";
    // std::string ftg_topic = "/drive_disparity_extender";
    std::string ftg_topic = "/drive_ftg";


    /// create ROS subscribers and publishers
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr lidar_sub_;
    rclcpp::Publisher<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr drive_pub_;

    // PID and FTG data subscribers
    rclcpp::Subscription<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr pid_sub_;
    rclcpp::Subscription<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr ftg_sub_;

    // use state machine to manage different states
    enum class DriveState {
        WALL_FOLLOWING,
        OBSTACLE_AVOIDANCE,
        EMERGENCY_STOP // remain for future use
    };

    // default state is wall following
    // DriveState current_state_ = DriveState::OBSTACLE_AVOIDANCE;
    DriveState current_state_ = DriveState::WALL_FOLLOWING;

    double front_view_angle = 30.0 * M_PI / 180.0; // radians, for checking if obstacle is in front of the car

    double safe_distance_ = 1.0; // meters, threshold for considering an obstacle too close
    double time_gap = 1.0; // seconds, time gap to maintain from the obstacle when in obstacle avoidance mode
    double last_time = 0.0;

    void lidar_callback(const sensor_msgs::msg::LaserScan::ConstSharedPtr scan_msg) 
    {   
        // manage incoming LiDAR scans and send it to the PID and FTG callbacks

        double current_time = this->now().seconds();
        if (current_state_ == DriveState::OBSTACLE_AVOIDANCE && current_time - last_time < time_gap) {
            // If we're in obstacle avoidance mode and haven't maintained the time gap, we can skip processing this scan
            return;
        }

        int center_idx = static_cast<int>(-scan_msg->angle_min / scan_msg->angle_increment);
        int spread = static_cast<int>(front_view_angle / scan_msg->angle_increment);

        bool has_obstacle_in_front = false;

        for (int i = center_idx - spread; i <= center_idx + spread; i++) {
            if (i >= 0 && i < static_cast<int>(scan_msg->ranges.size())) {
                float range = scan_msg->ranges[i];
                if (range > 0.1 && range < safe_distance_ && !std::isnan(range) && !std::isinf(range)) {
                    has_obstacle_in_front = true;
                    break; 
                }
            }
        }

        if (has_obstacle_in_front) {
            current_state_ = DriveState::OBSTACLE_AVOIDANCE;
        } else {
            current_state_ = DriveState::WALL_FOLLOWING;
        }

        last_time = this->now().seconds();

        // print log
        RCLCPP_INFO(this->get_logger(), "Current state: %s", 
            current_state_ == DriveState::WALL_FOLLOWING ? "WALL_FOLLOWING" : "OBSTACLE_AVOIDANCE");


    }

    void pid_callback(const ackermann_msgs::msg::AckermannDriveStamped::ConstSharedPtr pid_msg) 
    {   
        // Process incoming PID messages
        if (current_state_ == DriveState::WALL_FOLLOWING) {
            // If we're in wall following mode, we can directly publish the PID message
            drive_pub_->publish(*pid_msg);
        }
    }

    void ftg_callback(const ackermann_msgs::msg::AckermannDriveStamped::ConstSharedPtr ftg_msg) 
    {   
        // Process incoming FTG messages
        if (current_state_ == DriveState::OBSTACLE_AVOIDANCE) {
            // If we're in obstacle avoidance mode, we can directly publish the FTG message
            drive_pub_->publish(*ftg_msg);
        }
    }



};
int main(int argc, char ** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ReactiveFollowGap>());
    rclcpp::shutdown();
    return 0;
}