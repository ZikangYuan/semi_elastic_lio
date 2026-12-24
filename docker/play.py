#!/usr/bin/env python
"""Give a complete sequence to the node, faster than real time if possible (Python 2.7, ROS Melodic).

usage: play.py <data> <sequence> <report file>

This player sends the same messages in the same order as `rosbag play`, up to MAX_SPEED times faster,
and waits while it is more than MAX_AHEAD seconds of data in front of the last odometry of the node.
It is a convenience: `rosbag play` at 1x gave the same poses on urban08.

NCLT comes as raw files. nclt_messages() makes the messages of tools/nclt_to_rosbag.py (sweeps of
220 packets, IMU interpolated to 100 Hz) in memory, instead of a bag of 13 GB. The orientation of
the IMU, which the node does not use, is left empty.
"""
from __future__ import division, print_function

import heapq
import io
import os
import subprocess
import sys
import tarfile
import time

import numpy as np
import rosbag
import rospy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, PointCloud2, PointField

MAX_AHEAD = 1.5      # seconds of data; the node itself needs 60 IMU messages and two scans
MAX_SPEED = 3.0      # times real time
STALL = 120.0        # seconds without odometry before the player gives up
PACKETS = 220        # per sweep, as in the authors' tool
POINT = np.dtype({"names": ["x", "y", "z", "time", "ring"],
                  "formats": ["<f4", "<f4", "<f4", "<f4", "<u2"],
                  "offsets": [0, 4, 8, 16, 20], "itemsize": 22})
FIELDS = [PointField("x", 0, PointField.FLOAT32, 1), PointField("y", 4, PointField.FLOAT32, 1),
          PointField("z", 8, PointField.FLOAT32, 1), PointField("time", 16, PointField.FLOAT32, 1),
          PointField("ring", 20, PointField.UINT16, 1)]
HIT = np.dtype([("xyz", "<u2", 3), ("intensity", "u1"), ("ring", "u1")])
HEAD = np.dtype([("magic", "<u2", 4), ("hits", "<u4"), ("utime", "<u8"), ("pad", "<u4")])


def packets(stream):
    """Yield (utime, hits) from velodyne_hits.bin."""
    while True:
        raw = stream.read(HEAD.itemsize)
        if len(raw) < HEAD.itemsize:
            return
        head = np.frombuffer(raw, HEAD)[0]
        if not (head["magic"] == 44444).all():
            raise SystemExit("[play] velodyne_hits.bin: wrong magic number")
        size = int(head["hits"]) * HIT.itemsize
        raw = stream.read(size)
        if len(raw) < size:
            return
        yield int(head["utime"]), np.frombuffer(raw, HIT)


def cloud(points, utime):
    """Return a PointCloud2 with the fields that the authors' tool writes."""
    msg = PointCloud2(height=1, width=len(points), fields=FIELDS, is_dense=True,
                      point_step=POINT.itemsize, row_step=POINT.itemsize * len(points),
                      data=points.tobytes())
    msg.header.frame_id = "velodyne"
    msg.header.stamp = rospy.Time.from_sec(utime / 1e6)
    return msg


def nclt_sweeps(stream):
    """Yield the sweeps of tools/nclt_to_rosbag.py (function write_vel)."""
    source = packets(stream)
    start = previous = next(source)[0]
    parts = []
    for utime, hits in source:
        points = np.zeros(len(hits), POINT)
        xyz = hits["xyz"] * 0.005 - 100.0
        points["x"], points["y"], points["z"] = xyz[:, 0], -xyz[:, 1], -xyz[:, 2]
        ring = hits["ring"].astype(int)
        # A ring number that does not grow starts a new firing; at most 12 in a packet.
        firing = np.minimum(1 + np.cumsum(ring <= np.concatenate(([0], ring[:-1]))), 12)
        offset = np.floor(previous - start + (utime - previous) / 12.0 * firing)
        points["time"] = np.minimum(offset, utime - start)
        points["ring"] = ring
        parts.append(points)
        previous = utime
        if len(parts) == PACKETS:
            yield cloud(np.concatenate(parts), start)
            parts, start = [], utime


def nclt_imu(rows):
    """Yield the IMU messages of tools/nclt_to_rosbag.py (function write_ms25)."""
    def message(utime, row):
        msg = Imu()
        msg.header.frame_id = "imu_link"
        msg.header.stamp = rospy.Time.from_sec(utime)
        acc, gyr = msg.linear_acceleration, msg.angular_velocity
        acc.x, acc.y, acc.z = -row[5], -row[4], -row[6]
        gyr.x, gyr.y, gyr.z = -row[8], -row[7], -row[9]
        return msg

    last = None
    for row in rows:
        if last is not None:
            yield message((row[0] + last[0]) / 2e6, (row + last) * 0.5)
        yield message(row[0] / 1e6, row)
        last = row


def nclt_messages(data, day):
    """Yield (topic, message) in time order from the two archives of an NCLT day."""
    with tarfile.open(os.path.join(data, day + "_sen.tar.gz")) as archive:
        name = [n for n in archive.getnames() if n.endswith("/ms25.csv")][0]
        text = archive.extractfile(name).read()
    rows = np.loadtxt(io.BytesIO(text), delimiter=",")
    tar = subprocess.Popen(["tar", "-xzOf", os.path.join(data, day + "_vel.tar.gz"),
                            "--wildcards", "*velodyne_hits.bin"], stdout=subprocess.PIPE,
                           bufsize=1 << 20)

    def keyed(topic, messages, order):
        for count, msg in enumerate(messages):
            yield msg.header.stamp.to_sec(), order, count, topic, msg

    for item in heapq.merge(keyed("/imu_raw", nclt_imu(rows), 0),
                            keyed("/points_raw", nclt_sweeps(tar.stdout), 1)):
        yield item[3], item[4]
    if tar.wait() != 0:
        raise SystemExit("[play] the NCLT archive is not complete")


def bag_messages(path, topics):
    """Yield (topic, message) from a bag."""
    with rosbag.Bag(path) as bag:
        for topic, msg, _ in bag.read_messages(topics):
            yield topic, msg


class Player(object):
    """Send messages and keep the time of the last odometry."""

    def __init__(self):
        self.odometry = None
        self.count = 0
        self.changed = time.time()
        self.publishers = {}
        rospy.Subscriber("/Odometry_after_opt", Odometry, self.on_odometry, queue_size=1000)

    def on_odometry(self, msg):
        """Store the end time of the last sweep that the node has finished."""
        self.odometry = msg.header.stamp.to_sec()
        self.count += 1
        self.changed = time.time()

    def connect(self, topic, kind):
        """Create a publisher and wait for the node."""
        pub = rospy.Publisher(topic, kind, queue_size=2000)  # more than MAX_AHEAD of messages
        while pub.get_num_connections() == 0 and not rospy.is_shutdown():
            time.sleep(0.05)
        self.publishers[topic] = pub

    def wait_for_node(self, stamp, first):
        """Return when the message at `stamp` is not too far in front of the node."""
        begin = time.time()
        while not rospy.is_shutdown():
            reached = first if self.odometry is None else self.odometry
            if stamp - reached <= MAX_AHEAD:
                break
            if time.time() - max(self.changed, begin) > STALL:
                raise SystemExit("[play] no odometry for {:.0f} s: the node hangs".format(STALL))
            time.sleep(0.002)


def main():
    """Play one sequence and write how many messages were sent and processed."""
    data, name, report = sys.argv[1:4]
    if name.startswith("nclt"):
        lidar, imu = "/points_raw", "/imu_raw"
        messages = nclt_messages(data, "2013-01-10")
    else:
        lidar, imu = ("/velodyne_points", "/imu/data_raw") if name.startswith("urban") else \
            ("/hdl32e_left/velodyne_packets", "/imu/data")
        messages = bag_messages(os.path.join(data, name + ".bag"), [lidar, imu])
    rospy.init_node("player")
    player = Player()
    sent = {lidar: 0, imu: 0}
    begin = time.time()
    first = stamp = None
    for topic, msg in messages:
        if rospy.is_shutdown():
            break
        if topic not in player.publishers:
            player.connect(topic, type(msg))
        stamp = msg.header.stamp.to_sec()
        if first is None:
            first, begin = stamp, time.time()
        if topic == lidar:
            early = (stamp - first) / MAX_SPEED - (time.time() - begin)
            if early > 0:
                time.sleep(early)
        player.wait_for_node(stamp, first)
        player.publishers[topic].publish(msg)
        sent[topic] += 1
    while time.time() - player.changed < 15 and not rospy.is_shutdown():
        time.sleep(1)
    print("[play] {}: {} scans and {} IMU messages sent, {} sweeps processed; "
          "{:.0f} s of data in {:.0f} s".format(name, sent[lidar], sent[imu], player.count,
                                                stamp - first, player.changed - begin))
    with open(report, "w") as out:
        out.write("{}\n".format(sent[lidar]))


if __name__ == "__main__":
    main()
