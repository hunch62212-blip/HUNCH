"""vex_bridge.py - ROS 2 node around bridge_core.VexBridge. UNTESTED on a real Pi (the logic is unit-tested in pi/tests).

Subscribes: /cmd_vel (Twist), /estop (Bool true = latch, false = clear on the Pi side).
Publishes:  /odom (Odometry) + TF odom->base_link, /vex/faults (UInt8), /vex/link_ok (Bool).
"""
import math

import rclpy
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Bool, UInt8
from tf2_ros import TransformBroadcaster

from .bridge_core import VexBridge


class _SerialPort:
    """Non-blocking pyserial wrapper with the two methods VexBridge needs."""
    def __init__(self, path, baud):
        import serial
        self.s = serial.Serial(path, baud, timeout=0, write_timeout=0.05)

    def write(self, b):
        try:
            self.s.write(b)
        except Exception:      # a dropped write is covered by the Brain's 250 ms watchdog
            pass

    def read(self, n):
        return self.s.read(n)


class VexBridgeNode(Node):
    def __init__(self):
        super().__init__("vex_bridge")
        self.declare_parameter("port", "/dev/vex_drive")
        self.declare_parameter("baud", 115200)
        self.declare_parameter("rate_hz", 50.0)
        self.bridge = VexBridge(_SerialPort(self.get_parameter("port").value, self.get_parameter("baud").value))
        self.create_subscription(Twist, "cmd_vel", lambda m: self.bridge.set_cmd(m.linear.x, m.angular.z), 10)
        self.create_subscription(Bool, "estop", lambda m: self.bridge.estop() if m.data else self.bridge.clear_estop(), 10)
        self.odom_pub = self.create_publisher(Odometry, "odom", 10)
        self.fault_pub = self.create_publisher(UInt8, "vex/faults", 10)
        self.link_pub = self.create_publisher(Bool, "vex/link_ok", 10)
        self.tf = TransformBroadcaster(self)
        self.create_timer(1.0 / self.get_parameter("rate_hz").value, self.tick)

    def tick(self):
        self.bridge.tick()
        o = self.bridge.odom.o
        now = self.get_clock().now().to_msg()
        q = (math.sin(o.th / 2), math.cos(o.th / 2))
        m = Odometry(); m.header.stamp = now; m.header.frame_id = "odom"; m.child_frame_id = "base_link"
        m.pose.pose.position.x, m.pose.pose.position.y = o.x, o.y
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = q
        m.twist.twist.linear.x, m.twist.twist.angular.z = o.v, o.w
        m.pose.covariance[0] = m.pose.covariance[7] = 0.05; m.pose.covariance[35] = 0.02
        m.twist.covariance[0] = 0.02; m.twist.covariance[35] = 0.02
        self.odom_pub.publish(m)
        t = TransformStamped(); t.header.stamp = now; t.header.frame_id = "odom"; t.child_frame_id = "base_link"
        t.transform.translation.x, t.transform.translation.y = o.x, o.y
        t.transform.rotation.z, t.transform.rotation.w = q
        self.tf.sendTransform(t)
        self.fault_pub.publish(UInt8(data=self.bridge.faults & 0xFF))
        self.link_pub.publish(Bool(data=self.bridge.link_ok))


def main():
    rclpy.init()
    rclpy.spin(VexBridgeNode())


if __name__ == "__main__":
    main()
