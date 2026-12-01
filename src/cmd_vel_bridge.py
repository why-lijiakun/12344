#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from unitree_api.msg import Request
import json
import time

class CmdVelBridge(Node):
    def __init__(self):
        super().__init__('cmd_vel_bridge')

        self.subscription = self.create_subscription(
            Twist, '/cmd_vel', self.cmd_vel_callback, 10)

        self.publisher = self.create_publisher(
            Request, '/api/sport/request', 10)

        # 记录最后一次收到指令的时间
        self.last_msg_time = time.time()
        self.current_vx = 0.0
        self.current_vy = 0.0
        self.current_vyaw = 0.0

        # 开启一个高频定时器，每 0.1 秒给狗发一次心跳速度
        self.timer = self.create_timer(0.1, self.timer_callback)

        self.get_logger().info('🐶 Nav2 翻译官已启动！(带有0.5秒超时急停保护)')

    def cmd_vel_callback(self, msg):
        # 收到新指令，更新速度和时间
        self.current_vx = msg.linear.x
        self.current_vy = msg.linear.y
        self.current_vyaw = msg.angular.z
        self.last_msg_time = time.time()

    def timer_callback(self):
        # 超时保护逻辑：如果距离上次收到 Nav2 消息超过 0.5 秒，强行把速度清零
        if time.time() - self.last_msg_time > 0.5:
            self.current_vx = 0.0
            self.current_vy = 0.0
            self.current_vyaw = 0.0

        # 构造请求
        req = Request()
        req.header.identity.id = 1
        req.header.identity.api_id = 1008
        req.parameter = json.dumps({
            "x": self.current_vx,
            "y": self.current_vy,
            "yaw": self.current_vyaw
        })

        self.publisher.publish(req)

def main(args=None):
    rclpy.init(args=args)
    bridge = CmdVelBridge()
    rclpy.spin(bridge)
    bridge.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
