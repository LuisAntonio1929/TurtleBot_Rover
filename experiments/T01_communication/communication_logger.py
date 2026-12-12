#!/usr/bin/env python3
"""Passive ROS 2 topic reception logger; run inside the ROS container."""
import argparse
import csv
import json
import time
from collections import Counter
from datetime import datetime, timezone
from pathlib import Path

import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rclpy.serialization import serialize_message
from sensor_msgs.msg import LaserScan, Imu
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock

TOPICS = {'/scan': LaserScan, '/odom': Odometry, '/imu': Imu, '/clock': Clock}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--duration', type=float, default=60)
    p.add_argument('--warmup', type=float, default=5)
    p.add_argument('--distance', type=float, required=True)
    p.add_argument('--run', type=int, required=True)
    p.add_argument('--site', default='docker', choices=['docker', 'pi'])
    p.add_argument('--network', default='phone_hotspot')
    p.add_argument('--load', default='idle')
    p.add_argument('--output', type=Path, default=Path(__file__).resolve().parent / 'data')
    p.add_argument('--system-time', action='store_true', help='Use local system time instead of ROS /clock for receive_ros_ns')
    p.add_argument('--notes', default='')
    a = p.parse_args()
    if a.duration <= 0 or a.warmup < 0 or a.distance < 0 or a.run < 0:
        p.error('Invalid duration, warmup, distance or run')
    a.output.mkdir(parents=True, exist_ok=True)
    stem = f'{a.site}_{a.network}_{a.load}_distance_{a.distance:g}m_run_{a.run:02d}'
    path = a.output / (stem + '.csv')
    meta_path = a.output / (stem + '.json')
    if path.exists() or meta_path.exists():
        p.error(f'Output already exists: {stem}. Use a new run number.')
    rclpy.init()
    node = rclpy.create_node('communication_logger_' + a.site)
    from rclpy.parameter import Parameter
    node.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, not a.system_time)])
    qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE)
    rows = []
    counts = Counter()
    warm_counts = Counter()
    start = end = None
    interrupted = False
    def callback(msg, topic):
        now = time.monotonic_ns()
        if start is None:
            warm_counts[topic] += 1
            return
        if now >= end:
            return
        ros_now = node.get_clock().now().nanoseconds
        stamp = msg.clock if topic == '/clock' else msg.header.stamp
        stamp_ns = stamp.sec * 10**9 + stamp.nanosec
        counts[topic] += 1
        rows.append((topic, counts[topic], now, ros_now, stamp_ns, len(serialize_message(msg))))
    subscriptions = [node.create_subscription(cls, topic, lambda msg, t=topic: callback(msg, t), qos) for topic, cls in TOPICS.items()]
    endpoints = {}
    started_utc = None
    actual_duration = 0.0
    try:
        print(f'Warmup: {a.warmup:g} s (robot stationary)')
        deadline = time.monotonic() + a.warmup
        while time.monotonic() < deadline and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=min(0.1, max(0, deadline-time.monotonic())))
        for topic in TOPICS:
            endpoints[topic] = [{'node': x.node_namespace + '/' + x.node_name, 'type': x.topic_type, 'qos': str(x.qos_profile)} for x in node.get_publishers_info_by_topic(topic)]
            print(f'{topic}: {len(endpoints[topic])} publisher(s), {warm_counts[topic]} warmup messages')
        print('Recording...')
        started_utc = datetime.now(timezone.utc).isoformat()
        start = time.monotonic_ns()
        end = start + int(a.duration * 1e9)
        while rclpy.ok() and time.monotonic_ns() < end:
            rclpy.spin_once(node, timeout_sec=min(0.1, max(0, (end-time.monotonic_ns())/1e9)))
        interrupted = not rclpy.ok()
    except KeyboardInterrupt:
        interrupted = True
    finally:
        if start is not None:
            actual_duration = max(0, (min(time.monotonic_ns(), end)-start)/1e9)
        with path.open('x', newline='') as f:
            w = csv.writer(f)
            w.writerow(['topic','message_index','receive_monotonic_ns','receive_ros_ns','message_stamp_ns','serialized_size_bytes'])
            w.writerows(rows)
        metadata = dict(site=a.site, network=a.network, load=a.load, distance_m=a.distance, run=a.run, duration_requested_s=a.duration, duration_actual_s=actual_duration, start_monotonic_ns=start, started_utc=started_utc, interrupted=interrupted, use_sim_time=not a.system_time, notes=a.notes, counts={t:counts[t] for t in TOPICS}, warmup_counts=dict(warm_counts), publisher_endpoints=endpoints, subscriber_qos='best effort, volatile, depth 100')
        meta_path.write_text(json.dumps(metadata, indent=2))
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
        print(f'Saved {path} and {meta_path}')
        for t in TOPICS:
            print(f'{t}: {counts[t]} messages' + (' [NO DATA]' if not counts[t] else ''))

if __name__ == '__main__':
    main()
