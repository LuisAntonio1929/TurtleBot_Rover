#!/usr/bin/env python3
"""Mapping and navigation orchestration with reversible mode transitions."""
import json
from collections import deque
from datetime import datetime, timezone
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import threading
import time
import tempfile
import yaml
from tf2_ros import Buffer, TransformListener
from rclpy.time import Time
from action_msgs.msg import GoalStatusArray
from ament_index_python.packages import get_package_share_directory

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data, qos_profile_action_status_default
from rclpy.clock import Clock, ClockType
from rclpy.parameter import Parameter
from std_msgs.msg import String
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid, Odometry
from geometry_msgs.msg import PoseStamped, TwistStamped, PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap
from lifecycle_msgs.srv import GetState
from lifecycle_msgs.msg import State
from std_srvs.srv import Trigger
from action_msgs.srv import CancelGoal
from slam_toolbox.srv import Pause


class MissionManager(Node):
    def __init__(self):
        super().__init__('mission_manager')
        if not self.has_parameter('use_sim_time'):
            self.declare_parameter('use_sim_time', True)
        elif not self.get_parameter('use_sim_time').value:
            self.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, True)])

        self.declare_parameter('enable_motion', False)
        self.declare_parameter('enable_remote_shutdown', False)
        self.motion_enabled = self.get_parameter('enable_motion').value
        self.declare_parameter('map_directory', '/ros2_ws/src/turtlebot_maze_real/maps/exploration')
        self.directory = Path(self.get_parameter('map_directory').value)
        self.directory.mkdir(parents=True, exist_ok=True)
        self.events = deque(maxlen=80)
        self.event_lock = threading.Lock()
        self.event_seq = 0
        self.map_epoch = 0
        self.operation_started = None
        self._detail = ''
        self.state = 'IDLE'
        self.mode = 'manual'
        self.detail = 'Waiting for physical robot sensors' if self.motion_enabled else 'Motion disabled: verify hardware before enabling'
        self.busy = False
        self.procs = {}
        self.paused = False
        self.map_seen = False
        self.scan_time = self.odom_time = 0.0
        self.goal_active = False
        self.navigation_progress = None
        self.feedback_seen = 0.0
        self.goal_generation = 0
        self.stationary_since = None
        self.external_active = False
        self.loaded_map = ''
        self.saved_poses = {}
        self.localized = False
        self.pose_time = 0.0
        self.initial_sent = 0.0
        self.initial_stamp_ns = 0
        self.params_temp = None
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.initial_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.create_subscription(PoseStamped, '/mission/initial_pose', self.initial_pose, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.amcl_received, qos_profile_sensor_data)
        self.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status', self.action_status, qos_profile_action_status_default)
        self.loc_active = self.create_client(Trigger, '/lifecycle_manager_localization/is_active')
        self.last_vel = 0.0
        self.teleop_moving = False
        self.lock = threading.RLock()
        self.worker = None
        self.closing = False
        self.status = self.create_publisher(String, '/mission/status', 10)
        self.vel = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.create_subscription(String, '/mission/command', self.command, 10)
        self.create_subscription(PoseStamped, '/mission/goal', self.goal, 10)
        self.create_subscription(TwistStamped, '/mission/teleop', self.teleop, 10)
        self.create_subscription(LaserScan, '/scan', lambda _: setattr(self, 'scan_time', time.monotonic()), qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odom', self.odom_received, qos_profile_sensor_data)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, '/map', self.map_received, qos)
        self.nav = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.cancel = self.create_client(CancelGoal, '/navigate_to_pose/_action/cancel_goal')
        self.active = self.create_client(Trigger, '/lifecycle_manager_navigation/is_active')
        self.pause = self.create_client(Pause, '/slam_toolbox/pause_new_measurements')
        self.clear_global = self.create_client(ClearEntireCostmap, '/global_costmap/clear_entirely_global_costmap')
        self.clear_local = self.create_client(ClearEntireCostmap, '/local_costmap/clear_entirely_local_costmap')
        self.create_timer(0.2, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    @property
    def detail(self):
        return self._detail

    @detail.setter
    def detail(self, message):
        message = str(message)
        with self.event_lock:
            if message == self._detail:
                return
            self._detail = message
            self.event_seq += 1
            self.events.append(dict(seq=self.event_seq,
                time=datetime.now(timezone.utc).isoformat(timespec='seconds'),
                message=message))

    def event_snapshot(self):
        with self.event_lock:
            return list(self.events)

    def wait_nodes_gone(self, names, timeout=20):
        self.wait_for(lambda: not names.intersection(
            {n for n, _ in self.get_node_names_and_namespaces()}), timeout,
            'previous ROS nodes to disappear')

    def begin_new_map(self):
        # Called after old map publishers and localization nodes have stopped.
        self.loaded_map = ''
        self.localized = False
        self.initial_sent = self.pose_time = 0.0
        self.initial_stamp_ns = 0
        self.paused = False
        self.map_seen = False
        self.external_active = False
        self.saved_poses.clear()
        self.map_epoch += 1

    def maps(self):
        return sorted(p.stem for p in self.directory.glob('*.yaml') if re.fullmatch(r'[A-Za-z0-9_-]{1,64}', p.stem) and p.is_file())

    def action_status(self, msg):
        self.external_active = any(g.status in (1, 2, 3) for g in msg.status_list)

    def amcl_received(self, msg):
        if self.initial_sent and msg.header.frame_id == 'map' and Time.from_msg(msg.header.stamp).nanoseconds >= self.initial_stamp_ns:
            self.pose_time = time.monotonic()

    def publish_initial(self, pose):
        self.localized = False
        self.pose_time = 0.0
        self.initial_sent = time.monotonic()
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        self.initial_stamp_ns = Time.from_msg(msg.header.stamp).nanoseconds
        msg.pose.pose = pose
        msg.pose.covariance[0] = msg.pose.covariance[7] = 0.04
        msg.pose.covariance[35] = 0.0685
        self.initial_pub.publish(msg)

    def initial_pose(self, msg):
        if self.busy or self.state != 'MAP_LOADED' or msg.header.frame_id != 'map':
            return
        p, q = msg.pose.position, msg.pose.orientation
        if not all(math.isfinite(v) for v in (p.x, p.y, q.z, q.w)) or abs(q.z * q.z + q.w * q.w - 1) > 0.01:
            return
        self.publish_initial(msg.pose)
        self.detail = 'Initial pose sent; waiting for AMCL'

    def snapshot(self):
        t = self.tf.lookup_transform('map', 'base_footprint', Time())
        from geometry_msgs.msg import Pose
        p = Pose()
        p.position.x = t.transform.translation.x
        p.position.y = t.transform.translation.y
        p.orientation = t.transform.rotation
        return p

    def fresh_map_tf(self):
        try:
            tf = self.tf.lookup_transform('map', 'odom', Time())
            return Time.from_msg(tf.header.stamp).nanoseconds >= self.initial_stamp_ns
        except Exception:
            return False

    def map_received(self, msg):
        self.map_seen = bool(msg.info.width and msg.info.height)

    def odom_received(self, msg):
        now = time.monotonic()
        v = msg.twist.twist
        values = (v.linear.x, v.linear.y, v.angular.z)
        stationary = (all(math.isfinite(x) for x in values)
                      and math.hypot(v.linear.x, v.linear.y) < .005
                      and abs(v.angular.z) < .02)
        if not stationary or now - self.odom_time > .5:
            self.stationary_since = None
        if stationary and self.stationary_since is None:
            self.stationary_since = now
        self.odom_time = now

    def shutdown_allowed(self):
        return (self.get_parameter('enable_remote_shutdown').value
                and self.motion_enabled and not self.closing
                and self.state in ('IDLE', 'STOPPED', 'MAP_LOADED')
                and not self.goal_active and not self.external_active
                and not self.teleop_moving and self.ready()
                and 'nav' not in self.procs and 'explore' not in self.procs)

    def shutdown_stationary(self):
        now = time.monotonic()
        allowed_pubs = {
            (self.get_name(), self.get_namespace()),
            ('cmd_vel_watchdog', '/'),
        }
        external_pubs = [
            p for p in self.get_publishers_info_by_topic('/cmd_vel')
            if (p.node_name, p.node_namespace) not in allowed_pubs
        ]
        return (self.shutdown_allowed() and len(external_pubs) == 0
                and not self.nav.server_is_ready()
                and not {'bt_navigator', 'controller_server', 'explore', 'explore_node'}.intersection(
                    {n for n, _ in self.get_node_names_and_namespaces()})
                and self.stationary_since is not None
                and now - self.stationary_since >= 1.0
                and now - self.odom_time < .5)

    def progress_snapshot(self):
        if self.navigation_progress is None:
            return None
        return dict(self.navigation_progress,
                    stale=self.navigation_progress['status'] in ('SENDING', 'ACTIVE')
                    and (not self.feedback_seen or time.monotonic() - self.feedback_seen > 2.0))

    def ready(self):
        return (self.motion_enabled and time.monotonic() - min(self.scan_time, self.odom_time) < 2
                and self.vel.get_subscription_count() > 0
                and self.tf.can_transform('odom', 'base_footprint', Time()))

    def tick(self):
        with self.lock:
            if self.teleop_moving and (time.monotonic() - self.last_vel > .45 or not self.ready()):
                self.zero()
            if not self.busy and self.state == 'MAP_LOADED' and self.initial_sent and self.pose_time >= self.initial_sent and not self.localized:
                if self.tf.can_transform('map', 'base_footprint', Time()) and self.fresh_map_tf():
                    self.localized = True
                    self.detail = 'AMCL pose received; verify alignment then Navigate'
            if not self.busy and self.state in ('MAPPING', 'STOPPED', 'MAP_LOADED', 'NAVIGATION'):
                if any(p.poll() is not None for p in self.procs.values()) or (self.state in ('MAPPING', 'NAVIGATION') and not self.ready()):
                    if self.navigation_progress and self.navigation_progress['status'] in ('SENDING', 'ACTIVE'):
                        self.navigation_progress['status'] = 'INTERRUPTED'
                    self.state = 'ERROR'
                    self.detail = 'Process exited or hardware data unavailable; restart bringup'
                    self.busy = True
                    self.worker = threading.Thread(target=self.fail_stop, daemon=True)
                    self.worker.start()
            self.status.publish(String(data=json.dumps(dict(state=self.state, mode=self.mode,
                busy=self.busy, ready=self.ready(), map_available=self.map_seen,
                goal_active=self.goal_active, external_active=self.external_active, maps=self.maps(), loaded_map=self.loaded_map, localized=self.localized, detail=self.detail, map_epoch=self.map_epoch,
                elapsed=round(time.monotonic() - self.operation_started) if self.busy and self.operation_started is not None else 0,
                navigation_progress=self.progress_snapshot(),
                shutdown_enabled=self.get_parameter('enable_remote_shutdown').value and self.motion_enabled,
                shutdown_available=not self.busy and self.shutdown_allowed(),
                events=self.event_snapshot()))))

    def fail_stop(self):
        try:
            self.stop_proc('explore')
            self.stop_proc('nav')
            self.zero()
        finally:
            self.busy = False

    def zero(self):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        if self.motion_enabled:
            self.vel.publish(msg)
        self.teleop_moving = False

    def manual(self):
        return (self.state == 'NAVIGATION' or (self.state == 'MAPPING' and self.mode == 'manual')) and not self.busy and self.ready()

    def teleop(self, msg):
        with self.lock:
            if not self.manual() or self.goal_active or self.external_active:
                return
            x, z = msg.twist.linear.x, msg.twist.angular.z
            if not math.isfinite(x) or not math.isfinite(z):
                return
            out = TwistStamped()
            out.header.stamp = self.get_clock().now().to_msg()
            out.header.frame_id = 'base_link'
            out.twist.linear.x = max(-.10, min(.10, x))
            out.twist.angular.z = max(-.55, min(.55, z))
            self.vel.publish(out)
            self.last_vel = time.monotonic()
            self.teleop_moving = bool(x or z)

    def goal(self, pose):
        with self.lock:
            if not self.manual() or self.goal_active or self.external_active or not self.map_seen or not self.nav.server_is_ready():
                return
            if pose.header.frame_id != 'map' or not all(math.isfinite(x) for x in (pose.pose.position.x, pose.pose.position.y, pose.pose.orientation.z, pose.pose.orientation.w)):
                return
            self.zero()
            self.goal_active = True
            self.detail = 'Sending Nav2 goal'
            pose.header.stamp = self.get_clock().now().to_msg()
            goal = NavigateToPose.Goal()
            goal.pose = pose
            self.goal_generation += 1
            generation = self.goal_generation
            self.feedback_seen = 0.0
            self.navigation_progress = dict(status='SENDING') if self.state == 'NAVIGATION' else None
            try:
                self.nav.send_goal_async(goal, feedback_callback=lambda msg: self.goal_feedback(msg, generation)).add_done_callback(self.goal_response)
            except Exception as e:
                self.goal_active = False
                if self.navigation_progress is not None:
                    self.navigation_progress['status'] = 'ERROR'
                self.detail = str(e)

    def goal_feedback(self, msg, generation):
        with self.lock:
            if generation != self.goal_generation or not self.goal_active or self.state != 'NAVIGATION' or self.navigation_progress is None:
                return
            if self.navigation_progress['status'] not in ('SENDING', 'ACTIVE'):
                return
            f = msg.feedback
            def finite(v): return float(v) if math.isfinite(v) else None
            def seconds(d): return d.sec + d.nanosec / 1e9
            pose = f.current_pose.pose
            q = pose.orientation
            self.navigation_progress = dict(status='ACTIVE',
                navigation_time=seconds(f.navigation_time),
                distance_remaining=finite(f.distance_remaining),
                estimated_time_remaining=seconds(f.estimated_time_remaining),
                number_of_recoveries=int(f.number_of_recoveries),
                current_pose=dict(frame_id=f.current_pose.header.frame_id,
                    x=finite(pose.position.x), y=finite(pose.position.y),
                    yaw=finite(math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))))))
            self.feedback_seen = time.monotonic()

    def goal_response(self, future):
        try:
            handle = future.result()
            if not handle.accepted:
                raise RuntimeError('Goal rejected')
            if self.navigation_progress is not None:
                self.navigation_progress['status'] = 'ACTIVE'
            self.detail = 'Nav2 goal accepted'
            handle.get_result_async().add_done_callback(self.goal_result)
            if self.busy or self.state not in ('MAPPING', 'NAVIGATION') or self.mode != 'manual':
                handle.cancel_goal_async()
        except Exception as e:
            if self.navigation_progress is not None:
                self.navigation_progress['status'] = 'REJECTED_OR_ERROR'
            self.goal_active = False
            self.detail = str(e)

    def goal_result(self, future):
        try:
            status = future.result().status
            self.detail = f'Nav2 goal result status: {status} (4=succeeded, 5=canceled, 6=aborted)'
            if self.navigation_progress is not None:
                self.navigation_progress['status'] = {4: 'SUCCEEDED', 5: 'CANCELED', 6: 'ABORTED'}.get(status, 'UNKNOWN')
        except Exception as e:
            if self.navigation_progress is not None:
                self.navigation_progress['status'] = 'ERROR'
            self.detail = str(e)
        self.goal_active = False

    def command(self, msg):
        try:
            data = json.loads(msg.data)
            op = data['op']
            mode = data.get('mode', 'manual')
            name = data.get('name', '')
            if op not in ('start', 'stop', 'mode', 'save', 'cancel', 'load', 'navigate', 'stop_navigation', 'shutdown') or mode not in ('manual', 'auto'):
                raise ValueError('Invalid command')
            if op in ('save', 'load') and not re.fullmatch(r'[A-Za-z0-9_-]{1,64}', name):
                raise ValueError('Invalid map name')
        except Exception as e:
            self.detail = str(e)
            return
        with self.lock:
            if self.busy or self.closing or self.state in ('SHUTDOWN_REQUESTED', 'SHUTDOWN_UNCONFIRMED'):
                return
            if op == 'shutdown' and not self.shutdown_allowed():
                self.detail = 'Shutdown unavailable: enable authorization and stop mapping/navigation first'
                return
            if op == 'start' and (self.state not in ('IDLE', 'STOPPED', 'MAP_LOADED', 'NAVIGATION') or not self.ready()):
                self.detail = 'Start requires ready sensors and an available mapping/navigation state'
                return
            if op in ('stop', 'mode') and self.state != 'MAPPING':
                return
            if op == 'cancel' and self.state not in ('MAPPING', 'NAVIGATION'):
                return
            if op == 'load' and (self.state not in ('IDLE', 'STOPPED', 'MAP_LOADED') or name not in self.maps()):
                return
            if op == 'navigate' and (self.state != 'MAP_LOADED' or not self.localized or not self.ready()):
                return
            if op == 'stop_navigation' and self.state != 'NAVIGATION':
                return
            if op == 'cancel' and self.mode != 'manual':
                return
            if op == 'save' and (self.state not in ('MAPPING', 'STOPPED') or not self.map_seen):
                return
            self.busy = True
            self.operation_started = time.monotonic()
            if self.teleop_moving:
                self.zero()
            self.worker = threading.Thread(target=self.execute, args=(op, mode, name), daemon=True)
            self.worker.start()

    def spawn(self, key, launch, *args, package="turtlebot_maze_real"):
        if self.closing:
            raise RuntimeError('Shutting down')
        if key in self.procs:
            raise RuntimeError('Process already running: ' + key)
        self.detail = 'Starting ' + key + ': ' + launch
        self.procs[key] = subprocess.Popen(['ros2', 'launch', package, launch, *args], start_new_session=True)

    def stop_proc(self, key):
        p = self.procs.pop(key, None)
        if p is None:
            return
        self.detail = 'Stopping ' + key + ' launch'
        for sig, timeout in ((signal.SIGINT, 8), (signal.SIGTERM, 3), (signal.SIGKILL, 2)):
            try:
                os.killpg(p.pid, sig)
            except ProcessLookupError:
                break
            try:
                p.wait(timeout=timeout)
                break
            except subprocess.TimeoutExpired:
                continue

    def call(self, client, request, timeout=8):
        if not client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError('Service unavailable: ' + client.srv_name)
        future = client.call_async(request)
        end = time.monotonic() + timeout
        while not future.done() and time.monotonic() < end and not self.closing:
            time.sleep(.05)
        if not future.done():
            raise RuntimeError('Service timeout: ' + client.srv_name)
        return future.result()

    def clear_costmaps(self):
        self.detail = 'Clearing global and local costmaps'
        for client in (self.clear_global, self.clear_local):
            try:
                if client.wait_for_service(timeout_sec=2.0):
                    self.call(client, ClearEntireCostmap.Request(), timeout=4)
            except Exception as e:
                self.get_logger().warning(f'Costmap clear skipped ({client.srv_name}): {e}')

    def prepare_exploration(self):
        # Ensure map->base_footprint TF is active and costmaps are clean before launching explore.
        self.wait_for(lambda: self.tf.can_transform('map', 'base_footprint', Time()), 15, 'map->base_footprint TF')
        self.clear_costmaps()
        self.detail = 'Stabilizing TF and costmaps before exploration'
        time.sleep(1.5)

    def wait_for(self, predicate, timeout, label):
        self.detail = 'Waiting for ' + label
        end = time.monotonic() + timeout
        while time.monotonic() < end and not self.closing:
            if any(p.poll() is not None for p in self.procs.values()):
                raise RuntimeError('Launch exited while waiting for ' + label)
            if predicate():
                self.detail = 'Ready: ' + label
                return
            time.sleep(.2)
        raise RuntimeError('Timeout waiting for ' + label)

    def wait_lifecycle_nodes(self, names, label, timeout=90, action=False):
        deadline = time.monotonic() + timeout
        clients = {}
        pending = {}
        states = {name: 'discovering' for name in names}
        last_report = None
        try:
            for name in names:
                clients[name] = self.create_client(GetState, '/' + name + '/get_state')
            while time.monotonic() < deadline and not self.closing:
                if any(p.poll() is not None for p in self.procs.values()):
                    raise RuntimeError('Launch exited while waiting for ' + label)
                now = time.monotonic()
                for name, client in clients.items():
                    if name in pending:
                        future, sent = pending[name]
                        if future.done():
                            del pending[name]
                            try:
                                state = future.result().current_state
                                states[name] = 'active' if state.id == State.PRIMARY_STATE_ACTIVE else state.label
                            except Exception:
                                states[name] = 'query failed; retrying'
                        elif now - sent >= 3.0:
                            client.remove_pending_request(future)
                            future.cancel()
                            del pending[name]
                            states[name] = 'no response; retrying'
                    if name not in pending:
                        if client.service_is_ready():
                            pending[name] = (client.call_async(GetState.Request()), now)
                        else:
                            states[name] = 'discovering'
                waiting = [name + ': ' + states[name] for name in names if states[name] != 'active']
                if not waiting:
                    if not action or self.nav.server_is_ready():
                        self.detail = label + ' active' + ('; NavigateToPose ready' if action else '')
                        self.get_logger().info(self.detail)
                        return
                    waiting = ['NavigateToPose action discovery']
                report = 'Waiting for ' + label + ' — ' + ', '.join(waiting)
                if report != last_report:
                    self.detail = report
                    last_report = report
                time.sleep(.25)
            raise RuntimeError('Timeout: ' + label + ' — ' + ', '.join(name + ': ' + states[name] for name in names) + ('; action ready=' + str(self.nav.server_is_ready()) if action else ''))
        finally:
            for name, client in clients.items():
                if name in pending:
                    future, _ = pending[name]
                    if not future.done():
                        client.remove_pending_request(future)
                        future.cancel()
                self.destroy_client(client)

    def wait_nav_ready(self, timeout=90):
        self.wait_lifecycle_nodes(('controller_server', 'smoother_server',
            'planner_server', 'route_server', 'behavior_server',
            'bt_navigator', 'waypoint_follower', 'velocity_smoother',
            'collision_monitor', 'docking_server'), 'Nav2', timeout, action=True)

    def wait_localization(self):
        self.wait_lifecycle_nodes(('map_server', 'amcl'), 'Map Server and AMCL')

    def cancel_all(self):
        self.detail = 'Canceling active Nav2 goals'
        if self.cancel.service_is_ready():
            response = self.call(self.cancel, CancelGoal.Request())
            if response.return_code not in (0, 2, 3):
                raise RuntimeError('Nav2 cancel rejected')
        elif self.goal_active or self.external_active:
            raise RuntimeError('Cancel service missing')
        self.wait_for(lambda: not self.goal_active and not self.external_active, 12, 'goal cancellation / idle')

    def toggle_pause(self):
        self.detail = 'Resuming SLAM measurements' if self.paused else 'Pausing SLAM measurements'
        if not self.call(self.pause, Pause.Request()).status:
            raise RuntimeError("SLAM pause request failed")
        self.paused = not self.paused

    def shutdown_robot(self):
        self.detail = 'Verifying stationary robot and exclusive control before shutdown'
        self.zero()
        end = time.monotonic() + 4.0
        while time.monotonic() < end and not self.closing:
            with self.lock:
                if self.shutdown_stationary():
                    break
            time.sleep(.1)
        else:
            raise RuntimeError('Shutdown refused: robot not confirmed stationary or another controller is present')
        with self.lock:
            if not self.shutdown_stationary():
                raise RuntimeError('Shutdown safety check failed')
        self.detail = 'Sending authorized SSH shutdown request'
        try:
            result = subprocess.run(['ros2', 'run', 'turtlebot_maze_real', 'shutdown_robot.py', '--non-interactive'],
                stdin=subprocess.DEVNULL, capture_output=True, text=True, timeout=20)
        except (OSError, subprocess.TimeoutExpired) as e:
            self.state = 'SHUTDOWN_UNCONFIRMED'
            self.detail = 'ERROR: Shutdown not confirmed; inspect robot before restarting bringup: ' + str(e)
            return
        if result.returncode:
            self.state = 'SHUTDOWN_UNCONFIRMED'
            self.detail = 'ERROR: Shutdown not confirmed; inspect robot before restarting bringup. ' + (result.stderr or result.stdout)[-350:].strip()
            return
        self.state = 'SHUTDOWN_REQUESTED'
        self.detail = 'Shutdown request accepted by SSH; verify OS has halted before switching power off'

    def execute(self, op, mode, name):
        try:
            self.detail = 'Working: ' + op
            if op == 'shutdown':
                self.shutdown_robot()
            elif op == 'start':
                self.navigation_progress = None
                if self.state in ('MAP_LOADED', 'NAVIGATION'):
                    self.detail = 'Switching from navigation to a new mapping session'
                    if self.state == 'NAVIGATION':
                        self.cancel_all()
                    self.stop_proc('explore')
                    self.stop_proc('nav')
                    self.zero()
                    self.stop_proc('localization')
                    self.stop_proc('slam')
                    self.wait_nodes_gone({'slam_toolbox', 'amcl', 'map_server', 'bt_navigator',
                        'controller_server', 'planner_server', 'lifecycle_manager_navigation',
                        'lifecycle_manager_localization', 'explore', 'explore_node'})
                    if self.params_temp:
                        self.params_temp.unlink(missing_ok=True)
                        self.params_temp = None
                    self.begin_new_map()
                    self.detail = 'Previous localization stopped; starting fresh SLAM'
                    self.spawn('slam', 'mapping_slam_toolbox.launch.py', 'use_sim_time:=true')
                    self.wait_for(lambda: self.map_seen, 60, 'new SLAM map')
                elif self.state == 'IDLE':
                    existing = {n for n, _ in self.get_node_names_and_namespaces()}
                    if existing.intersection({'slam_toolbox', 'amcl', 'map_server', 'bt_navigator', 'explore', 'explore_node'}):
                        raise RuntimeError('Stop externally launched SLAM/Nav2/AMCL/Explore first')
                    self.begin_new_map()
                    self.spawn('slam', 'mapping_slam_toolbox.launch.py', 'use_sim_time:=true')
                    self.wait_for(lambda: self.map_seen, 60, 'SLAM map')
                elif self.paused:
                    self.toggle_pause()
                self.saved_poses.clear()
                self.external_active = False
                self.spawn('nav', 'navigation.launch.py', 'use_sim_time:=true')
                self.wait_nav_ready(90)
                self.mode = mode
                if mode == 'auto':
                    self.prepare_exploration()
                    self.spawn('explore', 'exploration.launch.py', 'use_sim_time:=true')
                self.state = 'MAPPING'
                self.detail = 'Mapping ' + mode
            elif op in ('stop', 'mode'):
                if op == 'mode' and mode == self.mode:
                    return
                self.stop_proc('explore')
                self.wait_nodes_gone({'explore', 'explore_node'})
                self.cancel_all()
                self.zero()
                if op == 'stop':
                    self.stop_proc('nav')
                    self.external_active = False
                    self.toggle_pause()
                    self.state = 'STOPPED'
                    self.detail = 'Mapping paused; map retained for saving'
                else:
                    if 'nav' not in self.procs or self.procs['nav'].poll() is not None:
                        raise RuntimeError('Mapping Nav2 process is not running')
                    if not self.nav.server_is_ready():
                        raise RuntimeError('Mapping NavigateToPose action unavailable')
                    self.detail = 'Keeping existing SLAM and Nav2 active'
                    self.mode = mode
                    if mode == 'auto':
                        self.prepare_exploration()
                        self.spawn('explore', 'exploration.launch.py', 'use_sim_time:=true')
                    self.detail = 'Mapping ' + mode
            elif op == 'load':
                path = self.directory / (name + '.yaml')
                info = yaml.safe_load(path.read_text())
                image = (path.parent / info['image']).resolve()
                if not image.is_file():
                    raise RuntimeError('Map image missing')
                if self.state == 'IDLE':
                    existing = {n for n, _ in self.get_node_names_and_namespaces()}
                    if existing.intersection({'slam_toolbox', 'amcl', 'map_server', 'bt_navigator', 'explore', 'explore_node'}):
                        raise RuntimeError('Stop external navigation nodes first')
                pose = None
                self.stop_proc('explore')
                self.stop_proc('nav')
                self.zero()
                self.stop_proc('slam')
                self.stop_proc('localization')
                self.wait_nodes_gone({'slam_toolbox', 'amcl', 'map_server', 'bt_navigator',
                    'controller_server', 'planner_server', 'lifecycle_manager_navigation',
                    'lifecycle_manager_localization', 'explore', 'explore_node'})
                self.paused = False
                self.map_seen = False
                self.localized = False
                self.initial_sent = 0.
                self.pose_time = 0.
                self.external_active = False
                self.loaded_map = ''
                self.map_epoch += 1
                config = Path(get_package_share_directory('turtlebot_maze_real')) / 'config/nav2/burger_maze_dynamic.yaml'
                params = yaml.safe_load(config.read_text())
                params['amcl']['ros__parameters']['set_initial_pose'] = False
                if self.params_temp:
                    self.params_temp.unlink(missing_ok=True)
                with tempfile.NamedTemporaryFile(mode='w', suffix='.yaml', delete=False) as f:
                    yaml.safe_dump(params, f)
                    self.params_temp = Path(f.name)
                self.spawn('localization', 'localization_dynamic.launch.py', 'map:=' + str(path), 'params_file:=' + str(self.params_temp), 'use_sim_time:=true', 'autostart:=true')
                self.detail = 'Waiting for Map Server and AMCL lifecycle activation'
                self.wait_localization()
                self.wait_for(lambda: self.map_seen, 30, 'loaded map')
                self.wait_for(lambda: self.initial_pub.get_subscription_count() > 0, 15, 'AMCL initial pose subscriber')
                self.loaded_map = name
                self.state = 'MAP_LOADED'
                self.mode = 'manual'
                if pose is not None:
                    self.publish_initial(pose)
                    self.detail = 'Restoring saved SLAM pose; verify alignment'
                else:
                    self.detail = 'Map loaded; use Set Robot Pose to initialize AMCL'
            elif op == 'navigate':
                self.navigation_progress = None
                config = Path(get_package_share_directory('turtlebot_maze_real')) / 'config/nav2/burger_maze_dynamic.yaml'
                self.spawn('nav', 'navigation_launch.py', 'params_file:=' + str(config), 'use_sim_time:=true', 'autostart:=true', 'use_composition:=False', package='nav2_bringup')
                self.wait_nav_ready(90)
                self.wait_for(lambda: self.tf.can_transform('map', 'base_footprint', Time()), 15, 'map->base_footprint TF')
                self.clear_costmaps()
                self.state = 'NAVIGATION'
                self.mode = 'manual'
                self.detail = 'Navigation ready — select Goal Pose'
            elif op == 'stop_navigation':
                self.cancel_all()
                self.stop_proc('nav')
                self.zero()
                self.external_active = False
                self.state = 'MAP_LOADED'
                self.detail = 'Navigation stopped; map and AMCL retained'
            elif op == 'cancel':
                self.cancel_all()
                self.zero()
                self.detail = 'Navigation canceled / idle'
            elif op == 'save':
                base = self.directory / name
                if any(base.with_suffix(ext).exists() for ext in ('.yaml', '.pgm', '.png')):
                    raise FileExistsError('Map name already exists; choose another')
                self.detail = 'Saving occupancy grid to ' + name + '.yaml and .pgm'
                subprocess.run(['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', str(base), '--fmt', 'pgm', '--ros-args', '-p', 'use_sim_time:=true', '-p', 'save_map_timeout:=10.0'], check=True, timeout=35)
                if not base.with_suffix('.yaml').is_file() or not base.with_suffix('.pgm').is_file():
                    raise RuntimeError('Map files not found')
                if self.state == 'STOPPED':
                    try:
                        self.saved_poses[name] = self.snapshot()
                    except Exception as e:
                        self.get_logger().warning('Map saved without automatic pose: ' + str(e))
                self.detail = 'Saved ' + name + '.yaml and .pgm'
        except Exception as e:
            error = str(e)
            self.detail = 'ERROR: ' + error
            self.get_logger().error(error)
            if op not in ('save', 'shutdown'):
                self.stop_proc('explore')
                self.stop_proc('nav')
                self.external_active = False
                self.zero()
                self.state = 'ERROR'
                self.detail = 'ERROR: ' + error
        finally:
            self.busy = False

    def close(self):
        self.closing = True
        if self.worker and self.worker.is_alive():
            self.worker.join(timeout=3)
        for key in ('explore', 'nav', 'slam', 'localization'):
            self.stop_proc(key)
        if self.params_temp:
            self.params_temp.unlink(missing_ok=True)
        if rclpy.ok():
            self.zero()


def main():
    rclpy.init()
    node = MissionManager()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
