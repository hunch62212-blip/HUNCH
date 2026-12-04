"""ros_backend.py - connects the web UI to a running Nav2 stack. UNTESTED on hardware: written against the
Nav2 Jazzy Python API (nav2_simple_commander). Needs: map_server + amcl + Nav2 running (see pi/launch/navigation.launch.py).
"""
import math
import threading

import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from nav_msgs.msg import Path
from rclpy.node import Node


class RosBackend:
    def __init__(self):
        rclpy.init()
        self.node = Node("aegis_webui")
        self._pose = (0.0, 0.0, 0.0)
        self._path = []
        self._status = "IDLE"
        self.nav = BasicNavigator(node_name="aegis_webui_nav")
        self.node.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self._on_pose, 10)
        self.node.create_subscription(Path, "/plan", self._on_path, 10)
        threading.Thread(target=self._spin, daemon=True).start()

    def _spin(self):
        while rclpy.ok():
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if self._status == "MOVING" and self.nav.isTaskComplete():
                r = self.nav.getResult()
                self._status = "ARRIVED" if r == TaskResult.SUCCEEDED else "BLOCKED"

    def _on_pose(self, m):
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self._pose = (m.pose.pose.position.x, m.pose.pose.position.y, yaw)

    def _on_path(self, m):
        self._path = [(p.pose.position.x, p.pose.position.y) for p in m.poses][::3]

    def pose(self):
        return self._pose

    def path(self):
        return self._path

    def status(self):
        return self._status

    def go(self, x, y, th):
        g = PoseStamped()
        g.header.frame_id = "map"; g.header.stamp = self.nav.get_clock().now().to_msg()
        g.pose.position.x, g.pose.position.y = x, y
        g.pose.orientation.z, g.pose.orientation.w = math.sin(th / 2), math.cos(th / 2)
        self.nav.goToPose(g)
        self._status = "MOVING"

    def cancel(self, estop=False):
        self.nav.cancelTask()
        self._status = "ESTOP" if estop else "IDLE"
        # The hardware E-stop is separate: publish /estop (bridge sends the 0xFF frame) from the UI button.
        if estop:
            from std_msgs.msg import Bool
            pub = self.node.create_publisher(Bool, "/estop", 1)
            pub.publish(Bool(data=True))
