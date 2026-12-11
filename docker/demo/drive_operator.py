#!/usr/bin/env python3
"""Scripted "human operator" for the DRIVE simulation demo (replication helper, not upstream).

Replaces the Foxglove panel + joystick of docs/Installation.md:
  1. holds the deadman switch (publishes pause_drive=False at 10 Hz),
  2. calls drive/next_state to start geofence creation,
  3. teleoperates the simulated robot (cmd_teleop) around a circle to draw the geofence,
  4. drives back to the centre, confirms the geofence and starts the drive,
  5. waits until the protocol has completed nb_steps steps and returned to the 'ready' state.
Prints every DRIVE state transition and exits 0 when the protocol finished, 1 on timeout.
"""
import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from rclpy.node import Node
from std_msgs.msg import Bool, String
from std_srvs.srv import Empty

RADIUS = 6.0  # m, geofence circle radius
SPEED = 1.0  # m/s while drawing the geofence
TIMEOUT_S = 600.0


class Operator(Node):
    def __init__(self):
        super().__init__("drive_demo_operator")
        self.state = None
        self.progress = None
        self.pose = None
        self.states_seen = []
        self.deadman_pub = self.create_publisher(Bool, "pause_drive", 10)
        self.teleop_pub = self.create_publisher(Twist, "cmd_teleop", 10)
        self.create_subscription(String, "drive/viz/current_state", self.state_cb, 10)
        self.create_subscription(String, "drive/viz/nb_steps_completed", self.progress_cb, 10)
        self.create_subscription(PoseStamped, "pose", self.pose_cb, 10)
        self.next_cli = self.create_client(Empty, "drive/next_state")
        self.create_timer(0.1, lambda: self.deadman_pub.publish(Bool(data=False)))

    def state_cb(self, msg):
        if msg.data != self.state:
            self.get_logger().info(f"[demo] DRIVE state: {self.state} -> {msg.data}")
            self.states_seen.append(msg.data)
        self.state = msg.data

    def progress_cb(self, msg):
        if msg.data != self.progress and "steps completed" in msg.data:
            self.get_logger().info(f"[demo] {msg.data}")
        self.progress = msg.data

    def pose_cb(self, msg):
        p = msg.pose.position
        q = msg.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose = (p.x, p.y, yaw)
        self.n_pose = getattr(self, "n_pose", 0) + 1

    # helpers
    def spin_for(self, seconds, twist=None):
        # point_mass_sim integrates one 0.1-s step per received command, so teleop commands
        # must be published at exactly 10 Hz (as drive_ros_bridge does)
        end = time.time() + seconds
        next_pub = time.time()
        while time.time() < end:
            if twist is not None and time.time() >= next_pub:
                self.teleop_pub.publish(twist)
                next_pub += 0.1
            rclpy.spin_once(self, timeout_sec=0.01)

    def wait_state(self, name, timeout):
        end = time.time() + timeout
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.state == name:
                return True
        return False

    def next_state(self):
        if not self.next_cli.wait_for_service(timeout_sec=10.0):
            raise RuntimeError("drive/next_state service not available")
        fut = self.next_cli.call_async(Empty.Request())
        rclpy.spin_until_future_complete(self, fut, timeout_sec=10.0)
        self.spin_for(0.5)

    def drive_to(self, gx, gy, tol=0.3):
        end = time.time() + 60.0
        next_pub = time.time()
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.01)
            if self.pose is None or time.time() < next_pub:
                continue
            next_pub += 0.1
            x, y, yaw = self.pose
            dx, dy = gx - x, gy - y
            dist = math.hypot(dx, dy)
            if dist < tol:
                break
            err = math.atan2(dy, dx) - yaw
            err = (err + math.pi) % (2 * math.pi) - math.pi
            t = Twist()
            t.angular.z = max(-1.0, min(1.0, 1.5 * err))
            t.linear.x = 0.0 if abs(err) > 0.4 else min(1.0, dist)
            self.teleop_pub.publish(t)
        self.spin_for(0.5, Twist())


def main():
    rclpy.init()
    op = Operator()
    t0 = time.time()
    ok = op.wait_state("waiting_state", 60.0)
    if not ok:
        print("[demo] drive_ros_bridge did not reach 'waiting' state", flush=True)
        sys.exit(1)
    op.spin_for(2.0)  # let the deadman switch / pose settle

    op.next_state()  # waiting -> geofence_creation
    if not op.wait_state("geofence_creation_state", 10.0):
        print("[demo] could not start geofence creation", flush=True)
        sys.exit(1)
    # Teleop a full circle of radius RADIUS (counter-clockwise, centre at (0, RADIUS))
    circle = Twist()
    circle.linear.x = SPEED
    circle.angular.z = SPEED / RADIUS
    op.get_logger().info(f"[demo] drawing a geofence circle of radius {RADIUS} m")
    op.spin_for(0.97 * 2 * math.pi * RADIUS / SPEED, circle)
    op.spin_for(0.5, Twist())

    op.next_state()  # geofence_creation -> ready
    if not op.wait_state("ready_state", 10.0):
        print("[demo] geofence was not confirmed", flush=True)
        sys.exit(1)
    op.get_logger().info(f"[demo] geofence confirmed at pose {op.pose}, driving to the centre")
    op.drive_to(0.0, RADIUS)
    op.get_logger().info(f"[demo] at pose {op.pose}")

    op.next_state()  # ready -> running
    if not op.wait_state("running_state", 10.0):
        print("[demo] drive did not start", flush=True)
        sys.exit(1)
    # The protocol stops itself (running -> ready) once nb_steps steps are completed
    finished = op.wait_state("ready_state", TIMEOUT_S)
    op.spin_for(3.0)  # let the node write the overview figures
    print(f"[demo] states visited: {' -> '.join(op.states_seen)}", flush=True)
    print(f"[demo] operator finished in {time.time() - t0:.0f} s, protocol finished: {finished}", flush=True)
    op.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if finished else 1)


if __name__ == "__main__":
    main()
