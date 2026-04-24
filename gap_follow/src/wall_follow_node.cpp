#include "rclcpp/rclcpp.hpp"
#include <string>
#include "sensor_msgs/msg/laser_scan.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "ackermann_msgs/msg/ackermann_drive_stamped.hpp"

class WallFollow : public rclcpp::Node {

public:
    WallFollow() : Node("wall_follow_node")
    {
        // TODO: create ROS subscribers and publishers
        scan_sub = this->create_subscription<sensor_msgs::msg::LaserScan>(
            lidarscan_topic, 10, std::bind(&WallFollow::scan_callback, this, std::placeholders::_1));
        drive_pub = this->create_publisher<ackermann_msgs::msg::AckermannDriveStamped>(drive_topic, 10);
    }

private:
    // PID CONTROL PARAMS
    // TODO: double kp =
    // TODO: double kd =
    // TODO: double ki =
    double kp = 4.0;
    // double kd = 4.3;
    double kd = 2.2;
    double ki = 0.3;

    double servo_offset = 0.0;
    double prev_error = 0.0;
    double error = 0.0;
    double integral = 0.0;

    //double dist_wall = 1.0; // desired distance to the wall
    double dist_wall = 1.0;
    double L = 1.0; // look ahead distance for pure pursuit

    double time_gap = 0;
    double prev_time = 0; // for calculating time gap in PID control

    double alpha = 0.0; // error angle

    int scan_count = 0; // for logging purposes, to avoid spamming logs

    double a = 0.01;
    double b = 0.01;

    // Topics
    std::string lidarscan_topic = "/scan";
    std::string drive_topic = "/drive";
    /// TODO: create ROS subscribers and publishers
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub;
    rclcpp::Publisher<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr drive_pub;

    sensor_msgs::msg::LaserScan::ConstSharedPtr scan_msg;

    double get_range(float* range_data, double angle)
    {
        /*
        Simple helper to return the corresponding range measurement at a given angle. Make sure you take care of NaNs and infs.

        Args:
            range_data: single range array from the LiDAR
            angle: between angle_min and angle_max of the LiDAR

        Returns:
            range: range measurement in meters at the given angle
        */

        // TODO: implement
        
        int range_index = (int) ((angle - scan_msg->angle_min) / scan_msg->angle_increment);
        int num_ranges = scan_msg->ranges.size();
        if (range_index < 0 || range_index >= num_ranges) {
            return scan_msg->range_max;  // out of range, return max range
        }

        float range = range_data[range_index];
        if (std::isnan(range) || std::isinf(range)) {
            return scan_msg->range_max;  // invalid range, return max range
        }
        return range;
    }

    double get_error(float* range_data, double dist)
    {
        /*
        Calculates the error to the wall. Follow the wall to the left (going counter clockwise in the Levine loop). You potentially will need to use get_range()

        Args:
            range_data: single range array from the LiDAR
            dist: desired distance to the wall

        Returns:
            error: calculated error
        */

        // TODO:implement
        double theta = 30.0/180.0 * M_PI;  // 45 degrees in radians
        double tmp = get_range(range_data, M_PI_2 - theta);
        if (tmp < 0.01) {
            a = a;
        } else {
            a = tmp;
        }

        double tmp2 = get_range(range_data, M_PI_2);
        if (tmp2 < 0.01) {
            b = b;
        } else {
            b = tmp2;
        }

        alpha = std::atan2(a * std::cos(theta) - b, a * std::sin(theta));

        alpha = std::clamp(alpha, -M_PI / 6 + 0.01, M_PI / 3 - 0.01); // clamp alpha to avoid extreme steering angles

        double current_dist = b * std::cos(alpha);
        double next_dist = current_dist +  L * std::sin(alpha);
        double error = dist - next_dist;

        if (scan_count % 10 == 0) {
            RCLCPP_INFO(this->get_logger(), "a: %.2f, b: %.2f, alpha: %.2f, current_dist: %.2f, next_dist: %.2f, error: %.2f", a, b, alpha, current_dist, next_dist, error);
        }

        return error;
    }

    void pid_control(double error, double velocity)
    {
        /*
        Based on the calculated error, publish vehicle control

        Args:
            error: calculated error
            velocity: desired velocity

        Returns:
            None
        */
        double angle = 0.0;
        // TODO: Use kp, ki & kd to implement a PID controller
        if (time_gap > 0) {
            integral += error * time_gap;
            double derivative = (error - prev_error) / time_gap;
            angle = kp * error + ki * integral + kd * derivative;
        }

        prev_error = error;
        auto drive_msg = ackermann_msgs::msg::AckermannDriveStamped();
        // TODO: fill in drive message and publish
        drive_msg.header.stamp = this->now();
        drive_msg.drive.speed = velocity;
        drive_msg.drive.steering_angle = -angle;
        drive_msg.header.frame_id = "base_link";
        drive_pub->publish(drive_msg);

    }

    void scan_callback(const sensor_msgs::msg::LaserScan::ConstSharedPtr scan_msg) 
    {
        /*
        Callback function for LaserScan messages. Calculate the error and publish the drive message in this function.

        Args:
            msg: Incoming LaserScan message

        Returns:
            None
        */ 

        this->scan_msg = scan_msg;

        double error = get_error(const_cast<float*>(scan_msg->ranges.data()), dist_wall); // TODO: replace with error calculated by get_error()
        double velocity = 0.0; // TODO: calculate desired car velocity based on error
        double steer_angle = std::abs(alpha);

        if (steer_angle < M_PI / 18) {
            velocity = 1.0;
        } else if(steer_angle >= M_PI / 18 && steer_angle <= M_PI / 9) {
            velocity = 0.5;
        } else{
            velocity = 0.5;
        }

        // TODO: actuate the car with PID
        pid_control(error, velocity);

        // get time gap for PID control
        double now = this->now().seconds();
        time_gap = prev_time > 0 ? now - prev_time : 0;
        prev_time = now;

        scan_count++;
        
    }

};
int main(int argc, char ** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<WallFollow>());
    rclcpp::shutdown();
    return 0;
}