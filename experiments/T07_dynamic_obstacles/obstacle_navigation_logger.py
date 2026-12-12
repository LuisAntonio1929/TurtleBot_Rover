#!/usr/bin/env python3
"""Passive T07 recorder for the Mission Manager web interface (ROS 2 Jazzy)."""
import argparse, csv, json, math, time, sys, select
from pathlib import Path
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rclpy.parameter import Parameter
from rclpy.time import Time
from nav_msgs.msg import OccupancyGrid, Odometry, Path as RosPath
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener, TransformException

TERMINAL = {'SUCCEEDED','CANCELED','ABORTED','ERROR','INTERRUPTED','REJECTED_OR_ERROR','UNKNOWN'}
def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
def xy(p): return [float(p.position.x),float(p.position.y)]

class Recorder(Node):
    def __init__(self, folder):
        super().__init__('navigation_experiment_logger')
        self.set_parameters([Parameter('use_sim_time',Parameter.Type.BOOL,True)])
        self.folder=folder; self.start=None; self.end=None; self.goal=None; self.outcome=None
        self.active=False; self.initial_plan=None; self.map=None; self.base='base_footprint'; self.last_status=None
        self.recoveries=None; self.last_feedback=None; self.final_pose=None; self.initial_pose=None
        self.obstacle_events=[]; self.interventions=0; self.collisions=0; self.files=[]; self.last_poll=0; self.map_saved=False
        self.odom=self.writer('odometry.csv',['t_s','frame','x_m','y_m','linear_m_s'])
        self.traj=self.writer('trajectory.csv',['t_s','x_m','y_m','yaw_rad'])
        self.feedback=self.writer('feedback.csv',['t_s','navigation_time_s','remaining_m','recoveries'])
        self.events=self.writer('events.csv',['t_s','event','detail'])
        self.plans=self.writer('plans.csv',['t_s','plan_id','point_index','x_m','y_m']); self.plan_id=0
        self.tf=Buffer(node=self); self.listener=TransformListener(self.tf,self)
        live=QoSProfile(depth=30,reliability=ReliabilityPolicy.BEST_EFFORT)
        mapq=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid,'/map',self.on_map,mapq)
        self.create_subscription(Odometry,'/odom',self.on_odom,live)
        self.create_subscription(RosPath,'/plan',self.on_plan,live)
        self.create_subscription(PoseStamped,'/mission/goal',self.on_goal,10)
        self.create_subscription(String,'/mission/status',self.on_status,10)
        self.costmap_dir=folder/'costmap_snapshots'; self.costmap_dir.mkdir()
        self.costmap_last={}; self.costmap_count={}
        for topic in ('/global_costmap/costmap','/local_costmap/costmap'):
            self.create_subscription(OccupancyGrid,topic,lambda m,t=topic:self.on_costmap(m,t),live)
    def on_costmap(self,m,topic):
        if self.start is None or self.end is not None: return
        t=self.elapsed()
        if t-self.costmap_last.get(topic,-100)<0.5: return
        self.costmap_last[topic]=t
        i=m.info; p=i.origin
        if not i.width or not i.height: return
        name=topic.split('/')[1]; count=self.costmap_count.get(name,0)+1; self.costmap_count[name]=count
        np.savez_compressed(self.costmap_dir/f'{name}_{count:05d}.npz',grid=np.asarray(m.data,dtype=np.int8).reshape(i.height,i.width),resolution=float(i.resolution),origin=[p.position.x,p.position.y,yaw(p.orientation)],frame=m.header.frame_id,t_s=t)
    def mark_obstacle(self,event):
        t=self.elapsed(); self.obstacle_events.append(dict(event=event,t_s=t)); self.events.writerow([t,event,'operator marker']); print(f'{event}: {t:.2f} s',flush=True)
    def writer(self,name,fields):
        f=(self.folder/name).open('w',newline=''); self.files.append(f); w=csv.writer(f); w.writerow(fields); return w
    def elapsed(self): return time.monotonic()-self.start if self.start is not None else 0.
    def on_map(self,m):
        self.map=m
        if self.start is not None and not self.map_saved: self.save_map()
    def save_map(self):
        if self.map is None: return
        m=self.map; i=m.info; p=i.origin
        np.savez_compressed(self.folder/'map.npz',grid=np.asarray(m.data,dtype=np.int8).reshape(i.height,i.width),resolution=float(i.resolution),origin=[p.position.x,p.position.y,yaw(p.orientation)],frame=m.header.frame_id)
        self.map_saved=True
    def pose(self):
        try:
            tr=self.tf.lookup_transform('map',self.base,Time()).transform
            return [float(tr.translation.x),float(tr.translation.y),yaw(tr.rotation)]
        except TransformException: return None
    def on_goal(self,m):
        if self.start is not None or m.header.frame_id!='map': return
        self.start=time.monotonic(); self.goal=xy(m.pose)+[yaw(m.pose.orientation)]; self.initial_pose=self.pose(); self.save_map()
        self.events.writerow([0,'goal_received',json.dumps(self.goal)])
        print('Goal received; recording. Navigate normally in GUI.',flush=True)
    def on_odom(self,m):
        if m.child_frame_id: self.base=m.child_frame_id
        if self.start is not None and self.end is None:
            p=m.pose.pose; self.odom.writerow([self.elapsed(),m.header.frame_id,*xy(p),m.twist.twist.linear.x])
    def on_plan(self,m):
        if self.start is None or self.end is not None or m.header.frame_id!='map' or not m.poses: return
        p=np.array([xy(v.pose) for v in m.poses]);
        # Reject plans whose endpoint is clearly unrelated to the requested goal.
        if np.linalg.norm(p[-1]-np.array(self.goal[:2]))>.30: return
        self.plan_id+=1; t=self.elapsed()
        for i,v in enumerate(p): self.plans.writerow([t,self.plan_id,i,*v])
        if self.initial_plan is None: self.initial_plan=float(np.linalg.norm(np.diff(p,axis=0),axis=1).sum())
    def on_status(self,m):
        try: d=json.loads(m.data)
        except ValueError: return
        self.last_status=d
        if self.start is None or self.end is not None: return
        p=d.get('navigation_progress') or {}; s=p.get('status')
        if s in ('SENDING','ACTIVE') or d.get('goal_active'): self.active=True
        if self.active and not p.get('stale') and p.get('navigation_time') is not None:
            key=tuple(p.get(k) for k in ('navigation_time','distance_remaining','number_of_recoveries'))
            if key!=self.last_feedback:
                self.feedback.writerow([self.elapsed(),*key]); self.last_feedback=key
                if key[2] is not None: self.recoveries=max(self.recoveries or 0,int(key[2]))
        if self.active and s in TERMINAL: self.finish(s)
    def poll_pose(self):
        if self.start is None or self.end is not None: return
        t=self.elapsed()
        if t-self.last_poll>=.1:
            self.last_poll=t; p=self.pose()
            if p is not None: self.traj.writerow([t,*p])
    def finish(self,outcome):
        if self.end is not None: return
        self.final_pose=self.pose(); self.end=time.monotonic(); self.outcome=outcome
        if self.start is not None and self.final_pose is not None: self.traj.writerow([self.end-self.start,*self.final_pose])
        print(f'Acquisition finished: {outcome}',flush=True)
    def save(self,physical=None):
        for f in self.files: f.close()
        d=dict(obstacle_events=self.obstacle_events,costmap_snapshots=self.costmap_count,condition='obstacle',outcome=self.outcome,duration_s=self.end-self.start if self.start is not None and self.end is not None else None,goal=self.goal,initial_pose=self.initial_pose,final_pose=self.final_pose,initial_plan_m=self.initial_plan,recoveries=self.recoveries,manual_interventions=self.interventions,observed_collisions=self.collisions,physical_error_cm=physical,plan_count=self.plan_id,map_name=(self.last_status or {}).get('loaded_map'),timing='GUI goal receipt to terminal mission status (monotonic); manual fallback if needed')
        (self.folder/'metadata.json').write_text(json.dumps(d,indent=2)); print('Saved',self.folder)

def main():
    p=argparse.ArgumentParser(); p.add_argument('--run',type=int,required=True); p.add_argument('--timeout',type=float,default=300); p.add_argument('--data',type=Path,default=Path(__file__).resolve().parent/'data'); a=p.parse_args()
    if a.run<1 or a.timeout<=0: p.error('Positive run and timeout required')
    folder=a.data/f'run_{a.run:02d}'; folder.mkdir(parents=True,exist_ok=False)
    rclpy.init(); n=Recorder(folder); physical=None
    print('Waiting for GUI /mission/goal. Send ONE goal after localization.\nCommands: o + Enter (obstacle introduced), r + Enter (obstacle removed), i + Enter (intervention), c + Enter (collision), f + Enter (failed), Ctrl+C (interrupted).',flush=True)
    try:
        while rclpy.ok() and n.end is None:
            rclpy.spin_once(n,timeout_sec=.05); n.poll_pose()
            if n.start is not None and n.elapsed()>=a.timeout:
                n.finish('TIMEOUT'); print('STOP navigation using GUI now; logger does not stop robot.'); break
            if sys.stdin.isatty() and select.select([sys.stdin],[],[],0)[0]:
                k=sys.stdin.readline().strip().lower()
                if n.start is not None:
                    if k=='o': n.mark_obstacle('obstacle_introduced')
                    elif k=='r': n.mark_obstacle('obstacle_removed')
                    elif k=='i': n.interventions+=1; n.events.writerow([n.elapsed(),'intervention',''])
                    elif k=='c': n.collisions+=1; n.events.writerow([n.elapsed(),'collision',''])
                    elif k=='f': n.finish('MANUAL_FAILURE'); print('Stop robot using GUI.')
    except KeyboardInterrupt: n.finish('INTERRUPTED')
    finally:
        if n.end is None: n.finish('INTERRUPTED')
        if n.start is not None and sys.stdin.isatty():
            try:
                val=input('Physical endpoint error in cm (blank if not measured): ').strip()
                if val: physical=float(val); physical=physical if math.isfinite(physical) and physical>=0 else None
                for label,attr in [('Total manual interventions','interventions'),('Total observed collisions','collisions')]:
                    val=input(f'{label} [{getattr(n,attr)}]: ').strip()
                    if val: setattr(n,attr,max(0,int(val)))
            except (ValueError,KeyboardInterrupt,EOFError): pass
        n.save(physical); n.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
if __name__=='__main__': main()
