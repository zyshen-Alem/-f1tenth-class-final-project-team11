#include <algorithm>
#include <cmath>
#include <exception>
#include <fstream>
#include <limits>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "ackermann_msgs/msg/ackermann_drive_stamped.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>

class PurePursuit : public rclcpp::Node
{
    // Implement PurePursuit
    // This is just a template, you are free to implement your own node!

private:
    struct Waypoint
    {
        double x;
        double y;
        double speed;
    };

    std::string drive_topic_ = "/drive";
    std::string pose_topic_ = "/pf/viz/inferred_pose";
    std::string odom_topic_ = "/ego_racecar/odom";
    // std::string odom_topic_ = "/pf/pose/odom";
    std::string waypoint_path_;
    std::string marker_frame_ = "map";

    double lookahead_distance_ = 1.3;
    // double lookahead_distance_ = 0.5;
    double wheelbase_ = 0.33;
    double min_speed_ = 1.2;
    double max_speed_ = 3.0;
    double max_steering_angle_ = 0.4189;
    double waypoint_marker_scale_ = 0.08;
    bool use_waypoint_speed_ = true;

    std::vector<Waypoint> waypoints_;
    std::size_t last_nearest_index_ = 0;
    bool waypoints_loaded_ = false;

    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Publisher<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr drive_pub_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr waypoint_marker_pub_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr target_marker_pub_;

    static double clamp(double value, double min_value, double max_value)
    {
        return std::max(min_value, std::min(max_value, value));
    }

    static double squared_distance(double x1, double y1, double x2, double y2)
    {
        const double dx = x1 - x2;
        const double dy = y1 - y2;
        return dx * dx + dy * dy;
    }

    static double yaw_from_quaternion(const geometry_msgs::msg::Quaternion & orientation)
    {
        tf2::Quaternion quat(orientation.x, orientation.y, orientation.z, orientation.w);
        double roll = 0.0;
        double pitch = 0.0;
        double yaw = 0.0;
        tf2::Matrix3x3(quat).getRPY(roll, pitch, yaw);
        return yaw;
    }

    std::string default_waypoint_path() const
    {
        try {
            const std::string package_share = ament_index_cpp::get_package_share_directory("pure_pursuit");
            const std::string installed_path = package_share + "/waypoints/waypoints_car.csv";
            return installed_path;
        } catch (const std::exception &) {
            return "../waypoints/waypoints_car.csv";
        }
    }

    void load_waypoints()
    {
        std::ifstream waypoint_file(waypoint_path_);
        if (!waypoint_file.is_open()) {
            RCLCPP_ERROR(this->get_logger(), "Failed to open waypoint file: %s", waypoint_path_.c_str());
            return;
        }

        waypoints_.clear();
        std::string line;
        while (std::getline(waypoint_file, line)) {
            if (line.empty()) {
                continue;
            }

            std::stringstream line_stream(line);
            std::string token;
            std::vector<double> values;

            while (std::getline(line_stream, token, ',')) {
                std::stringstream token_stream(token);
                double value = 0.0;
                token_stream >> value;
                if (!token_stream.fail()) {
                    values.push_back(value);
                }
            }

            if (values.size() < 2) {
                continue;
            }

            const double waypoint_speed = values.size() >= 4 ? values[3] : max_speed_;
            waypoints_.push_back(Waypoint{values[0], values[1], waypoint_speed});
        }

        if (waypoints_.empty()) {
            RCLCPP_ERROR(this->get_logger(), "Waypoint file contains no valid waypoint rows: %s", waypoint_path_.c_str());
            return;
        }

        waypoints_loaded_ = true;
        RCLCPP_INFO(this->get_logger(), "Loaded %zu waypoints from %s", waypoints_.size(), waypoint_path_.c_str());
    }

    std::size_t find_nearest_waypoint(double x, double y)
    {
        double best_distance = std::numeric_limits<double>::max();
        std::size_t best_index = last_nearest_index_;

        for (std::size_t i = 0; i < waypoints_.size(); ++i) {
            const double distance = squared_distance(x, y, waypoints_[i].x, waypoints_[i].y);
            if (distance < best_distance) {
                best_distance = distance;
                best_index = i;
            }
        }

        last_nearest_index_ = best_index;
        return best_index;
    }

    std::pair<std::size_t, Waypoint> find_goal_waypoint(double x, double y, double yaw)
    {
        const std::size_t nearest_index = find_nearest_waypoint(x, y);

        for (std::size_t offset = 0; offset < waypoints_.size(); ++offset) {
            const std::size_t index = (nearest_index + offset) % waypoints_.size();
            const auto & waypoint = waypoints_[index];
            const double dx = waypoint.x - x;
            const double dy = waypoint.y - y;
            const double local_x = std::cos(yaw) * dx + std::sin(yaw) * dy;
            const double local_y = -std::sin(yaw) * dx + std::cos(yaw) * dy;
            const double distance = std::hypot(local_x, local_y);

            if (local_x > 0.0 && distance >= lookahead_distance_) {
                return {index, waypoint};
            }
        }

        return {nearest_index, waypoints_[nearest_index]};
    }

    void publish_waypoint_markers(const Waypoint & goal_waypoint)
    {
        auto waypoint_marker = visualization_msgs::msg::Marker();
        waypoint_marker.header.stamp = this->now();
        waypoint_marker.header.frame_id = marker_frame_;
        waypoint_marker.ns = "pure_pursuit_waypoints";
        waypoint_marker.id = 0;
        waypoint_marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
        waypoint_marker.action = visualization_msgs::msg::Marker::ADD;
        waypoint_marker.scale.x = waypoint_marker_scale_;
        waypoint_marker.color.a = 1.0;
        waypoint_marker.color.r = 0.0;
        waypoint_marker.color.g = 0.6;
        waypoint_marker.color.b = 1.0;
        waypoint_marker.pose.orientation.w = 1.0;

        waypoint_marker.points.reserve(waypoints_.size() + 1);
        for (const auto & waypoint : waypoints_) {
            geometry_msgs::msg::Point point;
            point.x = waypoint.x;
            point.y = waypoint.y;
            point.z = 0.0;
            waypoint_marker.points.push_back(point);
        }
        if (!waypoints_.empty()) {
            geometry_msgs::msg::Point first_point;
            first_point.x = waypoints_.front().x;
            first_point.y = waypoints_.front().y;
            first_point.z = 0.0;
            waypoint_marker.points.push_back(first_point);
        }
        waypoint_marker_pub_->publish(waypoint_marker);

        auto target_marker = visualization_msgs::msg::Marker();
        target_marker.header.stamp = this->now();
        target_marker.header.frame_id = marker_frame_;
        target_marker.ns = "pure_pursuit_target";
        target_marker.id = 1;
        target_marker.type = visualization_msgs::msg::Marker::SPHERE;
        target_marker.action = visualization_msgs::msg::Marker::ADD;
        target_marker.scale.x = 0.25;
        target_marker.scale.y = 0.25;
        target_marker.scale.z = 0.25;
        target_marker.color.a = 1.0;
        target_marker.color.r = 1.0;
        target_marker.color.g = 0.0;
        target_marker.color.b = 0.0;
        target_marker.pose.position.x = goal_waypoint.x;
        target_marker.pose.position.y = goal_waypoint.y;
        target_marker.pose.position.z = 0.0;
        target_marker.pose.orientation.w = 1.0;
        target_marker_pub_->publish(target_marker);
    }

    void track_pose(const geometry_msgs::msg::Pose & pose, const std::string & frame_id)
    {
        if (!waypoints_loaded_) {
            return;
        }

        marker_frame_ = frame_id.empty() ? marker_frame_ : frame_id;

        const double x = pose.position.x;
        const double y = pose.position.y;
        const double yaw = yaw_from_quaternion(pose.orientation);

        const auto goal_pair = find_goal_waypoint(x, y, yaw);
        const auto & goal_waypoint = goal_pair.second;

        const double dx = goal_waypoint.x - x;
        const double dy = goal_waypoint.y - y;
        const double goal_x_vehicle = std::cos(yaw) * dx + std::sin(yaw) * dy;
        const double goal_y_vehicle = -std::sin(yaw) * dx + std::cos(yaw) * dy;
        const double lookahead = std::max(std::hypot(goal_x_vehicle, goal_y_vehicle), 1e-3);
        const double curvature = 2.0 * goal_y_vehicle / (lookahead * lookahead);
        const double steering_angle = clamp(
            std::atan(wheelbase_ * curvature),
            -max_steering_angle_,
            max_steering_angle_);

        double commanded_speed = max_speed_;
        if (use_waypoint_speed_) {
            commanded_speed = goal_waypoint.speed;
        } else {
            const double steering_ratio = std::abs(steering_angle) / max_steering_angle_;
            commanded_speed = max_speed_ - steering_ratio * (max_speed_ - min_speed_);
        }
        commanded_speed = clamp(commanded_speed, min_speed_, max_speed_);

        auto drive_msg = ackermann_msgs::msg::AckermannDriveStamped();
        drive_msg.header.stamp = this->now();
        drive_msg.header.frame_id = marker_frame_;
        drive_msg.drive.steering_angle = steering_angle;
        drive_msg.drive.speed = commanded_speed;
        drive_pub_->publish(drive_msg);

        publish_waypoint_markers(goal_waypoint);
    }

    void pose_callback(const geometry_msgs::msg::PoseStamped::ConstSharedPtr pose_msg)
    {
        track_pose(pose_msg->pose, pose_msg->header.frame_id);
    }

    void odom_callback(const nav_msgs::msg::Odometry::ConstSharedPtr odom_msg)
    {
        track_pose(odom_msg->pose.pose, odom_msg->header.frame_id);
    }

public:
    PurePursuit() : Node("pure_pursuit_node")
    {
        this->declare_parameter<std::string>("drive_topic", drive_topic_);
        this->declare_parameter<std::string>("pose_topic", pose_topic_);
        this->declare_parameter<std::string>("odom_topic", odom_topic_);
        this->declare_parameter<std::string>("waypoint_path", default_waypoint_path());
        this->declare_parameter<double>("lookahead_distance", lookahead_distance_);
        this->declare_parameter<double>("wheelbase", wheelbase_);
        this->declare_parameter<double>("min_speed", min_speed_);
        this->declare_parameter<double>("max_speed", max_speed_);
        this->declare_parameter<double>("max_steering_angle", max_steering_angle_);
        this->declare_parameter<double>("waypoint_marker_scale", waypoint_marker_scale_);
        this->declare_parameter<bool>("use_waypoint_speed", use_waypoint_speed_);

        drive_topic_ = this->get_parameter("drive_topic").as_string();
        pose_topic_ = this->get_parameter("pose_topic").as_string();
        odom_topic_ = this->get_parameter("odom_topic").as_string();
        waypoint_path_ = this->get_parameter("waypoint_path").as_string();
        lookahead_distance_ = this->get_parameter("lookahead_distance").as_double();
        wheelbase_ = this->get_parameter("wheelbase").as_double();
        min_speed_ = this->get_parameter("min_speed").as_double();
        max_speed_ = this->get_parameter("max_speed").as_double();
        max_steering_angle_ = this->get_parameter("max_steering_angle").as_double();
        waypoint_marker_scale_ = this->get_parameter("waypoint_marker_scale").as_double();
        use_waypoint_speed_ = this->get_parameter("use_waypoint_speed").as_bool();

        load_waypoints();

        drive_pub_ = this->create_publisher<ackermann_msgs::msg::AckermannDriveStamped>(drive_topic_, 10);
        waypoint_marker_pub_ = this->create_publisher<visualization_msgs::msg::Marker>("/waypoints_marker", 1);
        target_marker_pub_ = this->create_publisher<visualization_msgs::msg::Marker>("/target_waypoint_marker", 1);

        pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
            pose_topic_, 10, std::bind(&PurePursuit::pose_callback, this, std::placeholders::_1));
        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            odom_topic_, 10, std::bind(&PurePursuit::odom_callback, this, std::placeholders::_1));

        RCLCPP_INFO(this->get_logger(), "Pure pursuit node ready. Listening on %s and %s",
            pose_topic_.c_str(), odom_topic_.c_str());
    }

    ~PurePursuit() {}
};
int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<PurePursuit>());
    rclcpp::shutdown();
    return 0;
}