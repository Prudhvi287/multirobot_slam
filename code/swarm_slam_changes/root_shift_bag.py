#!/usr/bin/env python3
"""Shift every timestamp in a ROS 2 bag so it starts at the same time as another bag.
Only time labels change: the message contents are untouched.

Usage (run on your machine, needs `pip install rosbags`):
  python3 shift_bag.py SRC_BAG DST_BAG --align-to ALIGN_BAG
  e.g. python3 shift_bag.py rosbags/small_run_01 rosbags/small_run_01_shifted --align-to rosbags/run_01
"""
import argparse
from pathlib import Path

from rosbags.highlevel import AnyReader
from rosbags.rosbag2 import Writer
from rosbags.typesys import Stores, get_typestore

ap = argparse.ArgumentParser()
ap.add_argument('src')
ap.add_argument('dst')
ap.add_argument('--align-to', required=True)
args = ap.parse_args()

ts = get_typestore(Stores.ROS2_HUMBLE)


def first_time(path):
    with AnyReader([Path(path)], default_typestore=ts) as r:
        return min(t for _, t, _ in r.messages())


offset = first_time(args.align_to) - first_time(args.src)   # ns added to every time
print('offset (s):', offset / 1e9)

n = 0
with AnyReader([Path(args.src)], default_typestore=ts) as r, Writer(Path(args.dst), version=8) as w:
    conns = {c.id: w.add_connection(c.topic, c.msgtype, typestore=ts) for c in r.connections}
    for c, t, raw in r.messages():
        msg = r.deserialize(raw, c.msgtype)
        if hasattr(msg, 'header'):                      # shift the sensor stamp too
            new = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec + offset
            msg.header.stamp.sec = new // 10**9
            msg.header.stamp.nanosec = new % 10**9
        w.write(conns[c.id], t + offset, ts.serialize_cdr(msg, c.msgtype))
        n += 1
print('wrote', n, 'messages to', args.dst)
