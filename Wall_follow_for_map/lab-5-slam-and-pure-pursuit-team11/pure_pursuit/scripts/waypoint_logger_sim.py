#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
import numpy as np
from numpy import linalg as LA
from os.path import expanduser
from time import gmtime, strftime
import math
import os

# A lightweight helper to replace ROS 1's tf.transformations
def euler_from_quaternion(x, y, z, w):
    t3 = +2.0 * (w * z + x * y)
    t4 = +1.0 - 2.0 * (y * y + z * z)
    yaw_z = math.atan2(t3, t4)
    return yaw_z # We only need yaw (Euler[2]) for your script

class WaypointLogger(Node):
    def __init__(self):
        super().__init__('waypoints_logger')
        
        # Setup the logging file
        home = expanduser('~')
        log_dir = home + '/f1tenth_ws/src/lab-5-slam-and-pure-pursuit-team11-main/waypoints/'
        file_path = strftime(log_dir + 'wp-%Y-%m-%d-%H-%M-%S', gmtime()) + '.csv'
        os.makedirs(log_dir, exist_ok=True)

        self.file = open(file_path, 'w')
        
        self.get_logger().info(f'Saving waypoints to: {file_path}')
        
        # Create the ROS 2 Subscriber
        self.subscription = self.create_subscription(
            Odometry,
            '/ego_racecar/odom',
            self.save_waypoint,
            10)

    def save_waypoint(self, msg):
        # Extract quaternion and get yaw
        q = msg.pose.pose.orientation
        yaw = euler_from_quaternion(q.x, q.y, q.z, q.w)
        
        # Calculate speed
        speed = LA.norm(np.array([
            msg.twist.twist.linear.x, 
            msg.twist.twist.linear.y, 
            msg.twist.twist.linear.z]), 2)
            
        # Print if linear x > 0
        if msg.twist.twist.linear.x > 0.:
            self.get_logger().info(f"Speed X: {msg.twist.twist.linear.x}")

        # Write to CSV
        self.file.write('%f, %f, %f, %f\n' % (
            msg.pose.pose.position.x,
            msg.pose.pose.position.y,
            yaw,
            speed))

    def destroy_node(self):
        # Cleanly close the file when the node is shut down
        self.file.close()
        self.get_logger().info('Goodbye! File closed.')
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    waypoint_logger = WaypointLogger()
    
    try:
        rclpy.spin(waypoint_logger)
    except KeyboardInterrupt:
        # Allows you to cleanly kill the node with Ctrl+C
        pass
    finally:
        waypoint_logger.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()