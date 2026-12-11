"""odom_to_tum: write nav_msgs/Odometry to a TUM trajectory file (t x y z qx qy qz qw).

  ros2 run pod_tools odom_to_tum --topic /Odometry --out traj.tum
"""
import argparse
import sys

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node


def main(argv=None):
    p = argparse.ArgumentParser()
    p.add_argument("--topic", default="/Odometry")
    p.add_argument("--out", required=True)
    args = p.parse_args(rclpy.utilities.remove_ros_args(argv or sys.argv)[1:])
    rclpy.init(args=argv)
    node = Node("odom_to_tum")
    f = open(args.out, "w")

    def cb(m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        q, o = m.pose.pose.position, m.pose.pose.orientation
        f.write(f"{t:.9f} {q.x:.6f} {q.y:.6f} {q.z:.6f} {o.x:.8f} {o.y:.8f} {o.z:.8f} {o.w:.8f}\n")

    node.create_subscription(Odometry, args.topic, cb, 1000)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    f.close()


if __name__ == "__main__":
    main()
