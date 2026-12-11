"""Pod health monitor: sensor and odometry rates, staleness and latency -> /diagnostics + /pod/status.

Each stream gets a DiagnosticStatus (OK / WARN below 80 % of the nominal rate or above the latency
limit / ERROR when stale or missing). The summary /pod/status is
  OK        everything nominal
  DEGRADED  the camera stream is missing or slow (LiDAR-inertial odometry still runs), odometry not
            ready yet, or the back end reports a problem (e.g. degenerate geometry)
  ERROR     LiDAR, IMU or odometry missing/stale: do not trust /pod/odometry
The back end publishes its own status (keyframes, loops, degeneracy, localized) on /diagnostics.

Only header stamps are read (raw CDR), so a 20k-point scan costs nothing to monitor.
Uses the ROS clock, so it also works on bag replay with use_sim_time.
"""
import struct
from collections import deque

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, Imu
from std_msgs.msg import Bool, String

try:
    from livox_ros_driver2.msg import CustomMsg
except ImportError:  # pragma: no cover
    CustomMsg = None

OK, WARN, ERROR = DiagnosticStatus.OK, DiagnosticStatus.WARN, DiagnosticStatus.ERROR
LEVEL_NAME = {OK: "OK", WARN: "WARN", ERROR: "ERROR"}


class Stream:
    def __init__(self, name, topic, hz, critical, max_latency):
        self.name, self.topic, self.hz = name, topic, hz
        self.critical, self.max_latency = critical, max_latency
        self.arrivals = deque()
        self.last_latency = None
        self.last_arrival = None

    def add(self, now, stamp):
        self.arrivals.append(now)
        self.last_arrival = now
        self.last_latency = now - stamp

    def status(self, now, window):
        while self.arrivals and self.arrivals[0] < now - window:
            self.arrivals.popleft()
        rate = len(self.arrivals) / window
        st = DiagnosticStatus(name=f"pod: {self.name}", hardware_id="pod")
        age = None if self.last_arrival is None else now - self.last_arrival
        st.values = [KeyValue(key="topic", value=self.topic),
                     KeyValue(key="rate_hz", value=f"{rate:.1f}"),
                     KeyValue(key="nominal_hz", value=f"{self.hz:.1f}"),
                     KeyValue(key="age_s", value="never" if age is None else f"{age:.2f}"),
                     KeyValue(key="latency_ms",
                              value="-" if self.last_latency is None else f"{1000 * self.last_latency:.1f}")]
        if age is None or age > max(1.0, 5.0 / self.hz):
            st.level, st.message = ERROR, "no data" if age is None else f"stale ({age:.1f} s)"
        elif rate < 0.8 * self.hz:
            st.level, st.message = WARN, f"slow: {rate:.1f} Hz of {self.hz:.0f}"
        elif self.last_latency is not None and self.last_latency > self.max_latency:
            st.level, st.message = WARN, f"latency {1000 * self.last_latency:.0f} ms"
        else:
            st.level, st.message = OK, f"{rate:.1f} Hz"
        return st


class HealthMonitor(Node):
    def __init__(self):
        super().__init__("pod_health")
        p = self.declare_parameter
        self.window = p("window", 5.0).value
        cfg = [
            ("lidar", p("lidar_topic", "/livox/lidar").value, CustomMsg, p("lidar_hz", 10.0).value, True, 0.25),
            ("imu", p("imu_topic", "/livox/imu").value, Imu, p("imu_hz", 200.0).value, True, 0.1),
            ("camera", p("camera_topic", "/camera/camera/infra1/image_rect_raw").value, Image,
             p("camera_hz", 30.0).value, False, 0.2),
            ("odometry", p("odom_topic", "/pod/odometry").value, Odometry, p("odom_hz", 10.0).value, True, 0.3),
        ]
        use_camera = p("camera", True).value
        sensor_qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT,
                                history=HistoryPolicy.KEEP_LAST)
        self.streams = []
        for name, topic, typ, hz, critical, max_lat in cfg:
            if (name == "camera" and not use_camera) or typ is None:
                continue
            s = Stream(name, topic, hz, critical, max_lat)
            self.streams.append(s)
            self.create_subscription(typ, topic, self._cb(s), sensor_qos, raw=True)
        self.ready = False
        self.create_subscription(Bool, "/pod/ready", self._ready,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.backend = None  # last DiagnosticStatus from the back end
        self.create_subscription(DiagnosticArray, "/diagnostics", self._diag, 10)
        self.pub_diag = self.create_publisher(DiagnosticArray, "/diagnostics", 10)
        self.pub_status = self.create_publisher(String, "/pod/status", 10)
        self.create_timer(1.0, self.report)
        self.last_summary = None

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _cb(self, s):
        def cb(raw):
            le = raw[1] == 1  # CDR encapsulation: 4 bytes, then header.stamp sec/nanosec
            sec, nsec = struct.unpack_from("<iI" if le else ">iI", raw, 4)
            s.add(self._now(), sec + nsec * 1e-9)
        return cb

    def _ready(self, msg):
        self.ready = msg.data

    def _diag(self, msg):
        for st in msg.status:
            if st.name == "pod_backend":
                self.backend = (self._now(), st)

    def report(self):
        now = self._now()
        out = DiagnosticArray()
        out.header.stamp = self.get_clock().now().to_msg()
        summary, reasons = OK, []
        for s in self.streams:
            st = s.status(now, self.window)
            out.status.append(st)
            if st.level != OK:
                reasons.append(f"{s.name} {st.message}")
                summary = max(summary, ERROR if (s.critical and st.level == ERROR) else WARN)
        if not self.ready:
            summary = max(summary, WARN)
            reasons.append("odometry not ready (keep the pod still at start)")
        if self.backend and now - self.backend[0] < 5.0 and self.backend[1].level != OK:
            summary = max(summary, WARN)
            reasons.append(f"backend: {self.backend[1].message}")
        text = {OK: "OK", WARN: "DEGRADED", ERROR: "ERROR"}[summary]
        top = DiagnosticStatus(name="pod: summary", hardware_id="pod", level=summary,
                               message=text + (": " + "; ".join(reasons) if reasons else ""))
        out.status.insert(0, top)
        self.pub_diag.publish(out)
        self.pub_status.publish(String(data=top.message))
        if top.message != self.last_summary:
            # rclpy refuses different severities from one call site: one call per level
            if summary == ERROR:
                self.get_logger().error(top.message)
            elif summary == WARN:
                self.get_logger().warning(top.message)
            else:
                self.get_logger().info(top.message)
            self.last_summary = top.message


def main():
    rclpy.init()
    node = HealthMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
