// #include "rclcpp/rclcpp.hpp"
// #include <string>
// #include <vector>
// #include <cmath>
// #include "sensor_msgs/msg/laser_scan.hpp"
// #include "nav_msgs/msg/odometry.hpp"
// #include "ackermann_msgs/msg/ackermann_drive_stamped.hpp"
// /// CHECK: include needed ROS msg type headers and libraries

// class FollowGap : public rclcpp::Node {
// // Implement Reactive Follow Gap on the car
// // This is just a template, you are free to implement your own node!

// public:
//     FollowGap() : Node("follow_gap_node")
//     {
//         this->declare_parameter("bubble_radius", 0.25);

//         bubble_radius_ = this->get_parameter("bubble_radius").as_double();

//         /// TODO: create ROS subscribers and publishers
//         lidar_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
//             lidarscan_topic, 10,
//             std::bind(&FollowGap::lidar_callback, this, std::placeholders::_1));

//         drive_pub_ = this->create_publisher<ackermann_msgs::msg::AckermannDriveStamped>(
//             drive_topic, 10);
//     }

// private:
//     // Distance threshold to consider for the 'bubble' around the closest point
//     double bubble_radius_;

//     double follow_gap_speed_ = 0.5; // m/s, speed to drive when following the gap

//     std::string lidarscan_topic = "/scan";
//     std::string drive_topic = "/drive_ftg";
//     // std::string drive_topic = "/drive";
//     /// TODO: create ROS subscribers and publishers
//     rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr lidar_sub_;
//     rclcpp::Publisher<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr drive_pub_;

//     void preprocess_lidar(float* ranges, int num_ranges)
//     {
//         // 1. Cap high values
//         for (int i = 0; i < num_ranges; i++) {
//             if (ranges[i] > 5.0) {
//                 ranges[i] = 5.0;
//             }
//         }

//         // 2. Running average over a window
//         int window = 6;
//         std::vector<float> smoothed(num_ranges);
//         for (int i = 0; i < num_ranges; i++) {
//             float sum = 0.0;
//             int count = 0;
//             for (int j = i - window / 2; j <= i + window / 2; j++) {
//                 if (j >= 0 && j < num_ranges) {
//                     sum += ranges[j];
//                     count++;
//                 }
//             }
//             smoothed[i] = sum / count;
//         }

//         // Copy smoothed values back
//         for (int i = 0; i < num_ranges; i++) {
//             ranges[i] = smoothed[i];
//         }
//     }

//     void find_max_gap(float* ranges, int* start, int* end, int num_ranges)
//     {
//         // Return the start index & end index of the max gap in free_space_ranges
//         int max_gap_start = 0;
//         int max_gap_end = 0;
//         int max_gap_length = 0;

//         int current_start = 0;
//         for (int i = 0; i < num_ranges; i++) {
//             if (ranges[i] > 0) {
//                 int current_length = i - current_start + 1;
//                 if (current_length > max_gap_length) {
//                     max_gap_length = current_length;
//                     max_gap_start = current_start;
//                     max_gap_end = i;
//                 }
//             } else {
//                 current_start = i + 1;
//             }
//         }

//         *start = max_gap_start;
//         *end = max_gap_end;
//     }

//     void find_best_point(float* ranges, int* indice, int gap_start, int gap_end)
//     {
//         // Return index of best point within the max gap
//         // Naive: Choose the furthest point within the gap
//         double max_dist = 0.0;
//         for (int i = gap_start; i <= gap_end; i++) {
//             if (ranges[i] > max_dist) {
//                 max_dist = ranges[i];
//                 *indice = i;
//             }
//         }
//     }


//     void lidar_callback(const sensor_msgs::msg::LaserScan::ConstSharedPtr scan_msg) 
//     {   
//         // Process each LiDAR scan as per the Follow Gap algorithm & publish an AckermannDriveStamped Message

//         /// TODO:

//         float* ranges = const_cast<float*>(scan_msg->ranges.data());
//         int num_ranges = scan_msg->ranges.size();
//         preprocess_lidar(ranges, num_ranges);

//         // Find closest point to LiDAR
//         int closest_index = 0;
//         float min_range = ranges[0];
//         for (int i = 1; i < num_ranges; i++) {
//             if (ranges[i] < min_range && ranges[i] > 0.1) {
//                 min_range = ranges[i];
//                 closest_index = i;
//             }
//         }

//         // Eliminate all points inside 'bubble' (set them to zero)
//         // bubble_radius_ is in index counts; scale by angular size of obstacle
//         double bubble_angle = std::atan(bubble_radius_ / min_range);
//         int bubble_indices = static_cast<int>(bubble_angle / scan_msg->angle_increment);
//         int bubble_start = closest_index - bubble_indices;
//         int bubble_end = closest_index + bubble_indices;
//         for (int i = bubble_start; i <= bubble_end; i++) {
//             if (i >= 0 && i < num_ranges) {
//                 ranges[i] = 0.0;
//             }
//         }

//         // Find max length gap
//         int max_gap_start = 0;
//         int max_gap_end = 0;
//         find_max_gap(ranges, &max_gap_start, &max_gap_end, num_ranges);

//         // Find the best point in the gap
//         int best_point_index = max_gap_start;
//         find_best_point(ranges, &best_point_index, max_gap_start, max_gap_end);

//         // Calculate angle of this point in ranges array
//         double angle = scan_msg->angle_min + best_point_index * scan_msg->angle_increment;

//         // Publish Drive message
//         auto drive_msg = ackermann_msgs::msg::AckermannDriveStamped();
//         drive_msg.header.stamp = this->now();
//         drive_msg.header.frame_id = "base_link";
//         drive_msg.drive.speed = follow_gap_speed_;
//         drive_msg.drive.steering_angle = angle;
//         drive_pub_->publish(drive_msg);
//     }

//     double to_radians(double degrees) {
//         return M_PI / 180 * degrees;
//     }

// };
// int main(int argc, char ** argv) {
//     rclcpp::init(argc, argv);
//     rclcpp::spin(std::make_shared<FollowGap>());
//     rclcpp::shutdown();
//     return 0;
// }

#include "rclcpp/rclcpp.hpp"
#include <string>
#include <vector>
#include <cmath>
#include "sensor_msgs/msg/laser_scan.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "ackermann_msgs/msg/ackermann_drive_stamped.hpp"
/// CHECK: include needed ROS msg type headers and libraries

class FollowGap : public rclcpp::Node {
// Implement Reactive Follow Gap on the car
// This is just a template, you are free to implement your own node!

public:
    FollowGap() : Node("follow_gap_node")
    {
        this->declare_parameter("bubble_radius", 0.5);
        this->declare_parameter("follow_gap_speed", 0.5);
        this->declare_parameter("max_lidar_range", 5.0);
        this->declare_parameter("window_size", 6);

        // this->declare_parameter("bubble_radius", 0.7);
        // this->declare_parameter("follow_gap_speed", 1.5);
        // this->declare_parameter("max_lidar_range", 5.0);
        // this->declare_parameter("window_size", 10);

        bubble_radius_ = this->get_parameter("bubble_radius").as_double();
        follow_gap_speed_ = this->get_parameter("follow_gap_speed").as_double();
        max_lidar_range_ = this->get_parameter("max_lidar_range").as_double();
        window_size_ = this->get_parameter("window_size").as_int();

        /// TODO: create ROS subscribers and publishers
        lidar_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            lidarscan_topic, 10,
            std::bind(&FollowGap::lidar_callback, this, std::placeholders::_1));

        drive_pub_ = this->create_publisher<ackermann_msgs::msg::AckermannDriveStamped>(
            drive_topic, 10);
    }

private:
    // Distance threshold to consider for the 'bubble' around the closest point
    double bubble_radius_;
    double follow_gap_speed_; // m/s, speed to drive when following the gap
    double max_lidar_range_; // Max range of the LiDAR, used for capping values
    int window_size_; // Window size for running average smoothing

    std::string lidarscan_topic = "/scan";
    std::string drive_topic = "/drive";
    /// TODO: create ROS subscribers and publishers
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr lidar_sub_;
    rclcpp::Publisher<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr drive_pub_;

    void preprocess_lidar(float* ranges, int num_ranges)
    {
        // 1. Cap high values
        for (int i = 0; i < num_ranges; i++) {
            if (ranges[i] > max_lidar_range_) {
                ranges[i] = max_lidar_range_;
            }
        }

        // 2. Running average over a window
        std::vector<float> smoothed(num_ranges);
        for (int i = 0; i < num_ranges; i++) {
            float sum = 0.0;
            int count = 0;
            for (int j = i - window_size_ / 2; j <= i + window_size_ / 2; j++) {
                if (j >= 0 && j < num_ranges) {
                    sum += ranges[j];
                    count++;
                }
            }
            smoothed[i] = sum / count;
        }

        // Copy smoothed values back
        for (int i = 0; i < num_ranges; i++) {
            ranges[i] = smoothed[i];
        }
    }

    void find_max_gap(float* ranges, int* start, int* end, int num_ranges)
    {
        // Return the start index & end index of the max gap in free_space_ranges
        int max_gap_start = 0;
        int max_gap_end = 0;
        int max_gap_length = 0;

        int current_start = 0;
        for (int i = 0; i < num_ranges; i++) {
            if (ranges[i] > 0) {
                int current_length = i - current_start + 1;
                if (current_length > max_gap_length) {
                    max_gap_length = current_length;
                    max_gap_start = current_start;
                    max_gap_end = i;
                }
            } else {
                current_start = i + 1;
            }
        }

        *start = max_gap_start;
        *end = max_gap_end;
    }

    void find_best_point(float* ranges, int* indice, int gap_start, int gap_end)
    {
        // Return index of best point within the max gap
        // Naive: Choose the furthest point within the gap
        double max_dist = 0.0;
        for (int i = gap_start; i <= gap_end; i++) {
            if (ranges[i] > max_dist) {
                max_dist = ranges[i];
                *indice = i;
            }
        }
    }


    void lidar_callback(const sensor_msgs::msg::LaserScan::ConstSharedPtr scan_msg) 
    {   
        // Process each LiDAR scan as per the Follow Gap algorithm & publish an AckermannDriveStamped Message

        /// TODO:

        float* ranges = const_cast<float*>(scan_msg->ranges.data());
        int num_ranges = scan_msg->ranges.size();
        preprocess_lidar(ranges, num_ranges);

        // Find closest point to LiDAR
        int closest_index = 0;
        float min_range = ranges[0];
        for (int i = 1; i < num_ranges; i++) {
            if (ranges[i] < min_range && ranges[i] > 0.1) {
                min_range = ranges[i];
                closest_index = i;
            }
        }

        // Eliminate all points inside 'bubble' (set them to zero)
        // bubble_radius_ is in index counts; scale by angular size of obstacle
        double bubble_angle = std::atan(bubble_radius_ / min_range);
        int bubble_indices = static_cast<int>(bubble_angle / scan_msg->angle_increment);
        int bubble_start = closest_index - bubble_indices;
        int bubble_end = closest_index + bubble_indices;
        for (int i = bubble_start; i <= bubble_end; i++) {
            if (i >= 0 && i < num_ranges) {
                ranges[i] = 0.0;
            }
        }

        // Find max length gap
        int max_gap_start = 0;
        int max_gap_end = 0;
        find_max_gap(ranges, &max_gap_start, &max_gap_end, num_ranges);

        // Find the best point in the gap
        int best_point_index = max_gap_start;
        find_best_point(ranges, &best_point_index, max_gap_start, max_gap_end);

        // Calculate angle of this point in ranges array
        double angle = scan_msg->angle_min + best_point_index * scan_msg->angle_increment;

        // Publish Drive message
        auto drive_msg = ackermann_msgs::msg::AckermannDriveStamped();
        drive_msg.header.stamp = this->now();
        drive_msg.header.frame_id = "base_link";
        drive_msg.drive.speed = follow_gap_speed_;
        drive_msg.drive.steering_angle = angle;
        drive_pub_->publish(drive_msg);
    }
};
int main(int argc, char ** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<FollowGap>());
    rclcpp::shutdown();
    return 0;
}