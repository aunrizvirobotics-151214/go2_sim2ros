"""Isaac Lab as a ROS 2 simulator for the Go2.

Same scene, 200 Hz physics and DC-motor actuator model as training.
Publishes:  /clock, /joint_states, /imu, /odom
Subscribes: /joint_command (sensor_msgs/JointState: target joint positions, matched by name)
"""
import argparse

from isaaclab.app import AppLauncher

parser = argparse.ArgumentParser(description=__doc__)
AppLauncher.add_app_launcher_args(parser)
args = parser.parse_args()
app = AppLauncher(args).app

from isaacsim.core.utils.extensions import enable_extension

enable_extension("isaacsim.ros2.bridge")
app.update()

import time

import rclpy
from builtin_interfaces.msg import Time
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, JointState

from isaaclab.scene import InteractiveScene
from isaaclab.sim import SimulationContext

from go2_sim2ros.tasks.manager_based.go2_sim2ros.go2_sim2ros_env_cfg import Go2FlatEnvCfg_PLAY

env_cfg = Go2FlatEnvCfg_PLAY()
env_cfg.scene.num_envs = 1

sim = SimulationContext(env_cfg.sim)
scene = InteractiveScene(env_cfg.scene)
sim.reset()
sim.set_camera_view([2.5, 2.5, 1.2], [0.0, 0.0, 0.3])

robot = scene["robot"]
dt = sim.get_physics_dt()
joint_index = {name: i for i, name in enumerate(robot.joint_names)}
targets = robot.data.default_joint_pos.clone()  # stand until the first command arrives
print(f"[go2_sim] physics dt {dt} s, joints {robot.joint_names}")

rclpy.init()
node = rclpy.create_node("go2_sim")
clock_pub = node.create_publisher(Clock, "/clock", 10)
joint_pub = node.create_publisher(JointState, "/joint_states", 10)
imu_pub = node.create_publisher(Imu, "/imu", 10)
odom_pub = node.create_publisher(Odometry, "/odom", 10)


def on_joint_command(msg):
    """Store new targets, matched by joint name."""
    for name, q in zip(msg.name, msg.position):
        i = joint_index.get(name)
        if i is not None:
            targets[0, i] = q


node.create_subscription(JointState, "/joint_command", on_joint_command, 10)

def ros_time(t):
    """Seconds (float) -> ROS time message."""
    msg = Time()
    msg.sec = int(t)
    msg.nanosec = int((t - int(t)) * 1e9)
    return msg


def publish_state(t):
    stamp = ros_time(t)
    clock_pub.publish(Clock(clock=stamp))
    d = robot.data

    js = JointState()
    js.header.stamp = stamp
    js.name = list(robot.joint_names)
    js.position = d.joint_pos[0].tolist()
    js.velocity = d.joint_vel[0].tolist()
    joint_pub.publish(js)

    w, x, y, z = d.root_quat_w[0].tolist()  # Isaac Lab: w FIRST
    wx, wy, wz = d.root_ang_vel_b[0].tolist()

    imu = Imu()
    imu.header.stamp = stamp
    imu.header.frame_id = "base"
    imu.orientation.x, imu.orientation.y, imu.orientation.z, imu.orientation.w = x, y, z, w
    imu.angular_velocity.x, imu.angular_velocity.y, imu.angular_velocity.z = wx, wy, wz
    imu_pub.publish(imu)

    odom = Odometry()
    odom.header.stamp = stamp
    odom.header.frame_id = "odom"
    odom.child_frame_id = "base"
    px, py, pz = d.root_pos_w[0].tolist()
    odom.pose.pose.position.x, odom.pose.pose.position.y, odom.pose.pose.position.z = px, py, pz
    odom.pose.pose.orientation = imu.orientation
    vx, vy, vz = d.root_lin_vel_b[0].tolist()  # body frame, as the policy expects
    odom.twist.twist.linear.x, odom.twist.twist.linear.y, odom.twist.twist.linear.z = vx, vy, vz
    odom.twist.twist.angular = imu.angular_velocity
    odom_pub.publish(odom)

sim_time = 0.0
step = 0
while app.is_running():
    wall_start = time.perf_counter()

    rclpy.spin_once(node, timeout_sec=0.0)   # 1. handle a waiting /joint_command, if any

    robot.set_joint_position_target(targets)  # 2. targets -> DC-motor model -> torques
    scene.write_data_to_sim()
    sim.step(render=(step % 4 == 0))          # 3. 5 ms of physics (draw every 4th step)
    scene.update(dt)
    sim_time += dt
    step += 1

    publish_state(sim_time)                   # 4. report the new state

    if step % 400 == 0:                       # every 2 s: a status line
        z = robot.data.root_pos_w[0, 2].item()
        vx = robot.data.root_lin_vel_b[0, 0].item()
        print(f"[go2_sim] t={sim_time:6.1f}s  height {z:.2f} m  vx {vx:+.2f} m/s"
              + ("  << FALLEN" if z < 0.15 else ""))

    remaining = dt - (time.perf_counter() - wall_start)  # 5. keep real-time speed
    if remaining > 0:
        time.sleep(remaining)

node.destroy_node()
rclpy.shutdown()
app.close()    