"""Smoke test: can Isaac Sim's Python talk ROS 2 Humble to the go2-ros2 container?"""
from isaaclab.app import AppLauncher

app = AppLauncher(headless=True).app  # start Isaac Sim first, as always

from isaacsim.core.utils.extensions import enable_extension

enable_extension("isaacsim.ros2.bridge")  # loads the internal ROS 2 libraries, incl. rclpy
app.update()

import time

import rclpy
from std_msgs.msg import String

rclpy.init()
node = rclpy.create_node("isaac_hello")
pub = node.create_publisher(String, "/isaac_hello", 10)

for i in range(20):
    msg = String()
    msg.data = f"hello from Isaac Sim #{i}"
    pub.publish(msg)
    node.get_logger().info(msg.data)
    time.sleep(0.5)

node.destroy_node()
rclpy.shutdown()
app.close()