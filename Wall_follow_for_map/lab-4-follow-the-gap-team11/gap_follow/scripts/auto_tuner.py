import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseWithCovarianceStamped
from ackermann_msgs.msg import AckermannDriveStamped
import subprocess
import time
import math
import itertools
import os
import signal
import random

class AutoTuner(Node):
    def __init__(self):
        super().__init__('auto_tuner_node')

        self.param_grid = {
            'bubble_radius': [0.3, 0.4, 0.5, 0.6, 0.7, 0.8],
            'window_size': [3, 5, 7, 10, 15],
            'follow_gap_speed': [1.0, 1.5, 2.0, 2.5]
        }

        keys, values = zip(*self.param_grid.items())
        self.param_combinations = [dict(zip(keys, v)) for v in itertools.product(*values)]
        random.shuffle(self.param_combinations)
        
        self.current_param_idx = 0
        self.best_score = 0.0 # 记录离起点的最远直线距离 (米)
        self.best_params = None

        self.odom_sub = self.create_subscription(
            Odometry, 
            '/ego_racecar/odom', 
            self.odom_callback, 
            10)
        
        self.drive_pub = self.create_publisher(AckermannDriveStamped, '/drive', 10)
        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)

        self.current_process = None
        self.last_x = 0.0
        self.last_y = 0.0
        self.current_x = 0.0
        self.current_y = 0.0
        
        # 【新增】记录起跑点坐标
        self.start_x = 0.0
        self.start_y = 0.0
        
        self.stuck_counter = 0
        self.max_distance_from_start = 0.0 # 【修改】记录本轮跑出的最远直线位移
        self.is_first_odom = True

        self.check_timer = self.create_timer(0.5, self.check_status)

        self.get_logger().info("AutoTuner 初始化完成，准备开始基于【最远直线位移】的参数搜索...")
        self.start_next_run()

    def start_next_run(self):
        if self.current_param_idx >= len(self.param_combinations):
            self.get_logger().info("========== 调参结束 ==========")
            self.get_logger().info(f"最佳参数: {self.best_params}")
            self.get_logger().info(f"最高得分 (离起点最远距离): {self.best_score:.2f} 米")
            rclpy.shutdown()
            return

        self.reset_environment()
        time.sleep(1.0) 

        params = self.param_combinations[self.current_param_idx]
        self.get_logger().info(f"\n--- 开始测试第 {self.current_param_idx + 1}/{len(self.param_combinations)} 组参数 ---")
        self.get_logger().info(f"参数: {params}")

        cmd = [
            'ros2', 'launch', 'gap_follow', 'reactive_node_launch.py',
            f'bubble_radius:={params["bubble_radius"]}',
            f'window_size:={params["window_size"]}',
            f'follow_gap_speed:={params["follow_gap_speed"]}',
        ]
        
        self.current_process = subprocess.Popen(cmd, preexec_fn=os.setsid)
        
        self.stuck_counter = 0
        self.max_distance_from_start = 0.0 
        self.is_first_odom = True 

    def odom_callback(self, msg: Odometry):
        self.current_x = msg.pose.pose.position.x
        self.current_y = msg.pose.pose.position.y
        
        # 【修改】拿到重置后的第一个坐标，作为计算直线位移的起点基准 (0点)
        if self.is_first_odom:
            self.start_x = self.current_x
            self.start_y = self.current_y
            self.last_x = self.current_x
            self.last_y = self.current_y
            self.is_first_odom = False

    def check_status(self):
        if self.current_process is None or self.is_first_odom:
            return

        # 1. 计算离起点的“直线最远位移” (Displacement)
        distance_from_start = math.hypot(self.current_x - self.start_x, self.current_y - self.start_y)
        if distance_from_start > self.max_distance_from_start:
            self.max_distance_from_start = distance_from_start
            
        # 2. 判断是否卡住 (依然用过去 0.5 秒的位移来判断小车是不是停住了)
        distance_moved_recently = math.hypot(self.current_x - self.last_x, self.current_y - self.last_y)
        if distance_moved_recently < 0.1:
            self.stuck_counter += 1
        else:
            self.stuck_counter = 0

        self.last_x = self.current_x
        self.last_y = self.current_y

        # 如果连续卡住 4 次（2秒），结束本轮
        if self.stuck_counter >= 4:
            self.get_logger().info(f"小车已卡住！本轮最远推进距离: {self.max_distance_from_start:.2f} 米")
            
            # 记录历史最佳成绩
            if self.max_distance_from_start > self.best_score:
                self.best_score = self.max_distance_from_start
                self.best_params = self.param_combinations[self.current_param_idx]
                self.get_logger().info(f">>> 发现新的最优参数！(推进距离: {self.best_score:.2f} 米) <<<")

            self.current_param_idx += 1
            self.start_next_run()

    def reset_environment(self):
        self.get_logger().info("正在重置环境...")

        if self.current_process is not None:
            try:
                os.killpg(os.getpgid(self.current_process.pid), signal.SIGTERM)
                self.current_process.wait(timeout=5.0)
            except Exception as e:
                self.get_logger().warn(f"清理进程时出现小错误 (可忽略): {e}")
            self.current_process = None

        drive_msg = AckermannDriveStamped()
        drive_msg.header.stamp = self.get_clock().now().to_msg()
        drive_msg.header.frame_id = "base_link"
        drive_msg.drive.speed = 0.0
        drive_msg.drive.steering_angle = 0.0
        self.drive_pub.publish(drive_msg)
        time.sleep(0.5)

        pose_msg = PoseWithCovarianceStamped()
        pose_msg.header.stamp = self.get_clock().now().to_msg()
        pose_msg.header.frame_id = "map"
        
        pose_msg.pose.pose.position.x = -2.0
        pose_msg.pose.pose.position.y = 0.0
        pose_msg.pose.pose.position.z = 0.0
        
        pose_msg.pose.pose.orientation.x = 0.0
        pose_msg.pose.pose.orientation.y = 0.0
        pose_msg.pose.pose.orientation.z = 0.0
        pose_msg.pose.pose.orientation.w = 1.0 
        
        self.pose_pub.publish(pose_msg)
        
        self.is_first_odom = True
        self.get_logger().info("位置重置指令已发送。")

def main(args=None):
    rclpy.init(args=args)
    auto_tuner = AutoTuner()
    try:
        rclpy.spin(auto_tuner)
    except KeyboardInterrupt:
        pass
    finally:
        if auto_tuner.current_process:
            try:
                os.killpg(os.getpgid(auto_tuner.current_process.pid), signal.SIGTERM)
            except Exception:
                pass
        auto_tuner.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()