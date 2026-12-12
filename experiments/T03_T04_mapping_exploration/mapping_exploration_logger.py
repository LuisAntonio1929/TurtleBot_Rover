#!/usr/bin/env python3
"""Passive mapping/exploration recorder. No robot-control publishers or clients."""
import argparse
import csv
import json
import math
from pathlib import Path
import select
import sys
import time
from datetime import datetime, timezone

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rclpy.time import Time
from nav_msgs.msg import OccupancyGrid, Odometry
from std_msgs.msg import String
from rosgraph_msgs.msg import Clock
from tf2_ros import Buffer, TransformListener, TransformException


def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


def stamp(s):
    return int(s.sec)*10**9+int(s.nanosec)


class Recorder(Node):
    def __init__(self, path, args):
        super().__init__('mapping_experiment_logger')
        self.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.path, self.args = path, args
        self.start = None
        self.stop = None
        self.last_map = None
        self.last_odom = None
        self.last_snapshot = -math.inf
        self.count = 0
        self.interventions = 0
        self.map_frame = 'map'
        self.base_frame = 'base_footprint'
        self.files = []
        self.maps = self.writer('map_evolution.csv', ['t_s','stamp_ns','width','height','resolution_m','origin_x','origin_y','origin_yaw','known_m2','free_m2','occupied_m2','unknown_m2'])
        self.odom = self.writer('odometry.csv', ['t_s','stamp_ns','frame','child_frame','x_m','y_m','yaw_rad'])
        self.events = self.writer('mission_events.csv', ['t_s','event','detail'])
        self.poses = self.writer('map_trajectory.csv', ['t_s','stamp_ns','frame','x_m','y_m'])
        self.tf = Buffer(node=self)
        self.listener = TransformListener(self.tf, self)
        live = QoSProfile(depth=30, reliability=ReliabilityPolicy.BEST_EFFORT)
        map_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, map_qos)
        self.create_subscription(Odometry, '/odom', self.on_odom, live)
        self.create_subscription(String, '/mission/status', self.on_status, live)
        self.clock_count = 0
        self.create_subscription(Clock, '/clock', self.on_clock, live)
        self.last_pose_poll = 0.

    def writer(self, filename, fields):
        f = (self.path/filename).open('w', newline='')
        self.files.append(f)
        w = csv.writer(f); w.writerow(fields); return w

    def elapsed(self):
        return time.monotonic()-self.start

    def on_clock(self, msg):
        self.clock_count += 1

    def on_status(self, msg):
        if self.start is not None:
            self.events.writerow([self.elapsed(), 'mission_status', msg.data])

    def on_odom(self, msg):
        self.last_odom = msg
        if msg.child_frame_id:
            self.base_frame = msg.child_frame_id
        if self.start is not None:
            p = msg.pose.pose
            self.odom.writerow([self.elapsed(),stamp(msg.header.stamp),msg.header.frame_id,msg.child_frame_id,p.position.x,p.position.y,yaw(p.orientation)])

    def on_map(self, msg):
        self.last_map = msg
        self.map_frame = msg.header.frame_id or 'map'
        if self.start is not None:
            self.record_map(msg, self.elapsed())

    def grid(self, msg):
        i = msg.info
        return np.asarray(msg.data, dtype=np.int8).reshape(i.height,i.width)

    def snapshot(self, msg, file, t):
        i = msg.info; p = i.origin
        np.savez_compressed(file, grid=self.grid(msg), resolution=float(i.resolution), origin=np.array([p.position.x,p.position.y,yaw(p.orientation)]), frame=msg.header.frame_id, t_s=t, stamp_ns=stamp(msg.header.stamp))

    def record_map(self, msg, t):
        i = msg.info; p=i.origin; a=self.grid(msg); s=i.resolution**2
        self.maps.writerow([t,stamp(msg.header.stamp),i.width,i.height,i.resolution,p.position.x,p.position.y,yaw(p.orientation),np.count_nonzero(a>=0)*s,np.count_nonzero((a>=0)&(a<=25))*s,np.count_nonzero(a>=65)*s,np.count_nonzero(a<0)*s])
        self.count += 1
        if t-self.last_snapshot>=self.args.snapshot_period:
            self.snapshot(msg,self.path/'snapshots'/f'map_{self.count:06d}.npz',t)
            self.last_snapshot=t

    def sample_pose(self):
        if self.start is None or time.monotonic()-self.last_pose_poll<0.2:
            return
        self.last_pose_poll=time.monotonic()
        try:
            tr=self.tf.lookup_transform(self.map_frame,self.base_frame,Time())
            p=tr.transform.translation
            self.poses.writerow([self.elapsed(),stamp(tr.header.stamp),self.map_frame,p.x,p.y])
        except TransformException:
            pass

    def begin(self):
        self.start=time.monotonic()
        self.events.writerow([0,'start','Manual marker: exploration starts'])
        if self.last_map is not None:
            self.record_map(self.last_map,0.)
        print('RECORDING. Start autonomous exploration now. Enter=finish; i=intervention; t=timeout; f=failed.',flush=True)

    def finish(self, outcome):
        duration=self.elapsed() if self.start is not None else 0.
        self.events.writerow([duration,'end',outcome])
        if self.start is not None and self.last_map is not None:
            msg=self.last_map; a=self.grid(msg); i=msg.info; p=i.origin
            self.snapshot(msg,self.path/'final_map.npz',duration)
            # Trinary Nav2-compatible image; raw occupancy values remain in NPZ.
            image=np.full(a.shape,205,dtype=np.uint8)
            image[(a>=0)&(a<=25)]=254; image[a>=65]=0
            with (self.path/'final_map.pgm').open('wb') as f:
                f.write(f'P5\n{i.width} {i.height}\n255\n'.encode()); f.write(np.flipud(image).tobytes())
            (self.path/'final_map.yaml').write_text(f'image: final_map.pgm\nmode: trinary\nresolution: {i.resolution}\norigin: [{p.position.x}, {p.position.y}, {yaw(p.orientation)}]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')
        for f in self.files: f.close()
        meta=dict(run=self.args.run,duration_s=duration,outcome=outcome,interventions=self.interventions,map_updates=self.count,clock_messages=self.clock_count,timeout_s=self.args.timeout,notes=self.args.notes,created_utc=datetime.now(timezone.utc).isoformat())
        (self.path/'metadata.json').write_text(json.dumps(meta,indent=2))
        print(f'Saved {self.path}: {outcome}, {duration:.1f} s, {self.count} map updates',flush=True)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--run',type=int,required=True)
    p.add_argument('--timeout',type=float,default=300,help='Recording deadline in seconds; does NOT stop robot')
    p.add_argument('--snapshot-period',type=float,default=5)
    p.add_argument('--notes',default='')
    a=p.parse_args()
    if a.run<1 or a.timeout<=0 or a.snapshot_period<=0: p.error('Positive run, timeout and snapshot period required')
    path=Path(__file__).resolve().parent/'data'/f'run_{a.run:02d}'
    path.mkdir(parents=True,exist_ok=False); (path/'snapshots').mkdir()
    rclpy.init(); node=Recorder(path,a); outcome='interrupted'
    try:
        print('Waiting. Start a NEW mapping session in GUI (not exploration yet). When the fresh map appears, press Enter here, then start autonomous exploration in GUI.',flush=True)
        while rclpy.ok():
            rclpy.spin_once(node,timeout_sec=.05); node.sample_pose()
            if node.start is not None and node.elapsed()>=a.timeout:
                outcome='timeout'; print('TIMEOUT: stop exploration in GUI now. Logger does not control robot.',flush=True); break
            if select.select([sys.stdin],[],[],0)[0]:
                raw=sys.stdin.readline()
                if raw=='': break
                key=raw.strip().lower()
                if node.start is None:
                    if key=='':
                        if node.last_map is None:
                            print('No map received yet; wait for fresh map and press Enter again.',flush=True)
                        else: node.begin()
                elif key=='i':
                    node.interventions+=1; node.events.writerow([node.elapsed(),'intervention','Manual intervention']); print('Intervention logged',flush=True)
                elif key in ('','t','f'):
                    outcome={'':'completed','t':'timeout','f':'failed'}[key]; break
    except KeyboardInterrupt:
        pass
    finally:
        node.finish(outcome); node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()

if __name__=='__main__': main()
