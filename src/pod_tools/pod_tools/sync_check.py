"""sync_check: log header stamp vs arrival time for every pod sensor stream.

For each topic it reports rate, gaps, stamp monotonicity, and the latency
(arrival - stamp) mean / std / min / max. A steady latency with a small std means
the stream is on host time; a std of several ms is the jitter the estimator has to
absorb. A huge latency (seconds or more) means the sensor is not synced to the host.

Usage:
  ros2 run pod_tools sync_check                       # default pod topics, report every 5 s
  ros2 run pod_tools sync_check --duration 600 --csv /tmp/sync.csv
"""
import argparse
import csv
import math
import sys
import time

import struct

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image, Imu, PointCloud2

try:
    from livox_ros_driver2.msg import CustomMsg
except ImportError:  # allow running without the driver built
    CustomMsg = None

DEFAULT_TOPICS = [
    ("/livox/lidar", "livox", 10.0),
    ("/livox/imu", "imu", 200.0),
    ("/camera/camera/infra1/image_rect_raw", "image", 30.0),
    ("/camera/camera/color/image_raw", "image", 30.0),
]
TYPES = {"livox": CustomMsg, "imu": Imu, "image": Image, "cloud": PointCloud2}


class Stream:
    def __init__(self, name, nominal_hz):
        self.name = name
        self.nominal = nominal_hz
        self.reset_window()
        self.total = 0
        self.total_gaps = 0
        self.total_backwards = 0
        self.lat_all = Welford()
        self.first_arrival = None
        self.last_stamp = None
        self.max_gap = 0.0

    def reset_window(self):
        self.n = 0
        self.gaps = 0
        self.lat = Welford()
        self.t0 = time.monotonic()

    def add(self, stamp, arrival):
        if self.first_arrival is None:
            self.first_arrival = arrival
        lat = arrival - stamp
        self.lat.add(lat)
        self.lat_all.add(lat)
        if self.last_stamp is not None:
            dt = stamp - self.last_stamp
            if dt <= 0:
                self.total_backwards += 1
            elif self.nominal and dt > 1.5 / self.nominal:
                self.gaps += 1
                self.total_gaps += 1
            self.max_gap = max(self.max_gap, dt)
        self.last_stamp = stamp
        self.n += 1
        self.total += 1


class Welford:
    def __init__(self):
        self.n, self.mean, self.m2 = 0, 0.0, 0.0
        self.min, self.max = math.inf, -math.inf

    def add(self, x):
        self.n += 1
        d = x - self.mean
        self.mean += d / self.n
        self.m2 += d * (x - self.mean)
        self.min = min(self.min, x)
        self.max = max(self.max, x)

    @property
    def std(self):
        return math.sqrt(self.m2 / (self.n - 1)) if self.n > 1 else 0.0


class SyncCheck(Node):
    def __init__(self, topics, period, csv_path):
        super().__init__("sync_check")
        self.streams = {}
        self.csv = None
        if csv_path:
            self.csv_file = open(csv_path, "w", newline="")
            self.csv = csv.writer(self.csv_file)
            self.csv.writerow(["topic", "stamp", "arrival"])
        qos = QoSProfile(depth=200, reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST)
        for topic, kind, hz in topics:
            msg_type = TYPES[kind]
            if msg_type is None:
                self.get_logger().warn(f"skip {topic}: livox_ros_driver2 msgs not importable")
                continue
            st = Stream(topic, hz)
            self.streams[topic] = st
            # raw=True: we only need header.stamp, which is the first field of every
            # message used here. Deserialising a 20k-point CustomMsg in Python takes
            # tens of ms and would corrupt the latency numbers.
            self.create_subscription(msg_type, topic, self._cb(st), qos, raw=True)
        self.create_timer(period, self.report)

    def _cb(self, st):
        def cb(raw):
            arrival = time.time()
            # CDR: 4-byte encapsulation header, then int32 sec, uint32 nanosec
            le = raw[1] == 1
            sec, nsec = struct.unpack_from("<iI" if le else ">iI", raw, 4)
            stamp = sec + nsec * 1e-9
            st.add(stamp, arrival)
            if self.csv:
                self.csv.writerow([st.name, f"{stamp:.9f}", f"{arrival:.9f}"])
        return cb

    def report(self, final=False):
        lines = ["", f"{'topic':42s} {'Hz':>7s} {'gaps':>5s} {'lat_ms':>8s} {'std_ms':>7s} "
                 f"{'min_ms':>8s} {'max_ms':>8s}"]
        for st in self.streams.values():
            if final:
                el = (time.time() - st.first_arrival) if st.first_arrival else 0
                hz = st.total / el if el > 0 else 0.0
                w, gaps = st.lat_all, st.total_gaps
            else:
                el = time.monotonic() - st.t0
                hz = st.n / el if el > 0 else 0.0
                w, gaps = st.lat, st.gaps
            if w.n == 0:
                lines.append(f"{st.name:42s} {'--':>7s}  NO DATA")
            else:
                lines.append(f"{st.name:42s} {hz:7.2f} {gaps:5d} {w.mean*1e3:8.2f} "
                             f"{w.std*1e3:7.2f} {w.min*1e3:8.2f} {w.max*1e3:8.2f}")
            if not final:
                st.reset_window()
        if final:
            lines.append("")
            for st in self.streams.values():
                lines.append(f"{st.name}: total={st.total} gaps={st.total_gaps} "
                             f"backwards={st.total_backwards} max_dt={st.max_gap*1e3:.1f} ms")
            # pairwise latency differences = relative stamp offsets between streams
            names = [s for s in self.streams.values() if s.lat_all.n]
            if len(names) > 1:
                ref = names[0]
                lines.append(f"relative offset vs {ref.name} (mean latency difference):")
                for st in names[1:]:
                    lines.append(f"  {st.name}: {(st.lat_all.mean - ref.lat_all.mean)*1e3:+.2f} ms")
        print("\n".join(lines), flush=True)


def main(argv=None):
    p = argparse.ArgumentParser()
    p.add_argument("--duration", type=float, default=0.0, help="seconds, 0 = until Ctrl-C")
    p.add_argument("--period", type=float, default=5.0)
    p.add_argument("--csv", default="")
    p.add_argument("--topic", action="append", default=[],
                   help="extra topic as name:kind:hz (kind = livox|imu|image|cloud)")
    p.add_argument("--only", action="store_true", help="use only --topic entries")
    args = p.parse_args(rclpy.utilities.remove_ros_args(argv or sys.argv)[1:])
    topics = [] if args.only else list(DEFAULT_TOPICS)
    for t in args.topic:
        n, k, hz = t.split(":")
        topics.append((n, k, float(hz)))

    rclpy.init(args=argv)
    node = SyncCheck(topics, args.period, args.csv)
    t_end = time.monotonic() + args.duration if args.duration > 0 else None
    try:
        while rclpy.ok() and (t_end is None or time.monotonic() < t_end):
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    node.report(final=True)
    if node.csv:
        node.csv_file.close()
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == "__main__":
    main()
