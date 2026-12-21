"""ROS-only half of the loopback TCP simulator adapter (never talks to hardware)."""
import gzip
import json
import math
import socketserver
import threading
import time
import os
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from builtin_interfaces.msg import Time
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from nav_msgs.msg import Odometry, OccupancyGrid, Path as NavPath
from sensor_msgs.msg import LaserScan
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Float64MultiArray
from nav2_msgs.action import NavigateToPose
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster
from clock_math import split_time
from settings import BRIDGE_PORT
from layout import MAP_ORIGIN, MAP_RESOLUTION, MAP_SIZE, map_cell_occupied


def timestamp(t):
    sec, nanosec = split_time(t)
    return Time(sec=sec, nanosec=nanosec)


class Adapter(Node):
    def __init__(self):
        super().__init__('go2_sim_adapter', parameter_overrides=[])
        self.condition=threading.Condition()
        self.results={};self.result_events=[];self.observations=[];self.costmap_stamps={}
        self.last_observation=None;self.last_sync_kind='idle';self.duplicate_results=[]
        self.physical_history=[];self.history_id=0
        self.probe_events=[];self.goal_epoch=0;self.goal_pending_old=False
        self.observation_pub=self.create_publisher(Float64MultiArray,'/go2_mppi/observation',10)
        self.create_subscription(Float64MultiArray,'/go2_mppi/step_result',self.on_result,10)
        self.clock_pub = self.create_publisher(Clock, '/clock', 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.scan_pub = self.create_publisher(LaserScan, '/scan', 10)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.map_pub = self.create_publisher(OccupancyGrid, '/map', qos)
        self.tf = TransformBroadcaster(self)
        self.static_tf = StaticTransformBroadcaster(self)
        self.create_subscription(Twist, '/cmd_vel', self.on_command, 10)
        self.create_subscription(NavPath, '/plan', self.on_plan, 10)
        self.client = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.command = [0., 0., 0.]
        self.command_t = -100.
        self.command_sequence = 0
        self.command_events=[]
        self.critic_diagnostics=[]
        self.latest_critic=[0.,0.,0.,0.]
        self.create_subscription(Float64MultiArray,'/go2_mppi/goal_motion',self.on_critic,10)
        self.costmaps=[]
        self.last_costmap={}
        for topic in ['/global_costmap/costmap','/local_costmap/costmap']:
            self.create_subscription(OccupancyGrid,topic,lambda msg,topic=topic:self.on_costmap(topic,msg),qos)
        self.t = 0.
        self.state = 'idle'
        self.goal_handle = None
        self.paths = []
        self.map_sent = False
        self.error_code = None
        self.error_message = ''

    def on_command(self, message):
        self.command = [message.linear.x, message.linear.y, message.angular.z]
        self.command_t = self.t
        self.command_sequence += 1
        self.command_events.append(dict(monotonic_ns=time.monotonic_ns(),sequence=self.command_sequence,
                                        sim_t=self.t,command=self.command.copy(),state=self.state))

    def on_plan(self, message):
        self.paths.append({'t': self.t, 'points': [[p.pose.position.x, p.pose.position.y] for p in message.poses]})

    def on_critic(self,message):
        self.latest_critic=list(message.data);self.critic_diagnostics.append(self.latest_critic)

    def on_costmap(self,topic,message):
        with self.condition:
            self.costmap_stamps[topic]=message.header.stamp.sec+message.header.stamp.nanosec/1e9
            self.condition.notify_all()
        if self.t-self.last_costmap.get(topic,-100.) < 1.: return
        self.last_costmap[topic]=self.t
        self.costmaps.append(dict(topic=topic,t=self.t,resolution=message.info.resolution,
            width=message.info.width,height=message.info.height,
            origin=[message.info.origin.position.x,message.info.origin.position.y],data=list(message.data)))

    def publish_map(self):
        grid = OccupancyGrid()
        grid.header.frame_id = 'map'
        grid.info.resolution = MAP_RESOLUTION
        grid.info.width = MAP_SIZE[0]
        grid.info.height = MAP_SIZE[1]
        grid.info.origin.position.x = MAP_ORIGIN[0]
        grid.info.origin.position.y = MAP_ORIGIN[1]
        grid.info.origin.orientation.w = 1.
        grid.data = [100 if map_cell_occupied(x,y) else 0
                     for y in range(MAP_SIZE[1]) for x in range(MAP_SIZE[0])]
        self.map_pub.publish(grid)
        for parent, child, z in [('map', 'odom', 0.), ('base_link', 'laser', .32)]:
            tr = TransformStamped()
            tr.header.frame_id, tr.child_frame_id = parent, child
            tr.transform.rotation.w = 1.
            tr.transform.translation.z = z
            self.static_tf.sendTransform(tr)
        self.map_sent = True

    def publish(self, data):
        self.t = data['t']
        key=int(data['observation_id'])
        if key>self.history_id:
            assert len(data['body_state'])==6 and data['body_state'][:3]==data['velocity']
            self.physical_history=(self.physical_history+[data['body_state']+data['applied']])[-6:]
            self.history_id=key
        assert key==self.history_id
        self.last_observation=dict(data)
        self.last_observation['history']=[self.physical_history[0]]*(6-len(self.physical_history))+list(self.physical_history)
        stamp = timestamp(self.t)
        clock = Clock()
        clock.clock = stamp
        self.clock_pub.publish(clock)
        if not self.map_sent: self.publish_map()
        odom = Odometry()
        odom.header.frame_id, odom.child_frame_id = 'odom', 'base_link'
        odom.header.stamp = stamp
        odom.pose.pose.position.x, odom.pose.pose.position.y = data['pose'][:2]
        yaw = data['pose'][2]
        odom.pose.pose.orientation.z = math.sin(yaw / 2)
        odom.pose.pose.orientation.w = math.cos(yaw / 2)
        odom.twist.twist.linear.x, odom.twist.twist.linear.y, odom.twist.twist.angular.z = data['velocity']
        self.odom_pub.publish(odom)
        tr = TransformStamped()
        tr.header = odom.header
        tr.child_frame_id = 'base_link'
        tr.transform.translation.x, tr.transform.translation.y = data['pose'][:2]
        tr.transform.rotation = odom.pose.pose.orientation
        self.tf.sendTransform(tr)
        scan = LaserScan()
        scan.header.stamp, scan.header.frame_id = stamp, 'laser'
        scan.angle_min, scan.angle_max = data['angle_min'], data['angle_min']+2*math.pi
        scan.angle_increment = 2 * math.pi / (len(data['scan']) - 1)
        scan.range_min, scan.range_max, scan.scan_time = .05, 12., .1
        scan.ranges = [float(v) for v in data['scan']]
        self.scan_pub.publish(scan)

    def on_result(self,message):
        values=list(message.data)
        if len(values)!=16:return
        key=int(values[0])
        with self.condition:
            if key in self.results:self.duplicate_results.append(key)
            self.results[key]=values
            self.result_events.append(dict(monotonic_ns=time.monotonic_ns(),values=values))
            self.condition.notify_all()

    def release_observation(self):
        data=self.last_observation
        if data is None:return
        # Before activation, let simulation clock/TF startup progress. No control
        # computation is requested in idle or terminal states.
        if self.state not in ['active','requesting']:return
        deadline=time.monotonic()+8.
        with self.condition:
            while self.costmap_stamps.get('/local_costmap/costmap',-1)<data['t']-1e-8:
                if self.state in ['succeeded','aborted','rejected','canceled']:return
                remaining=deadline-time.monotonic()
                if remaining<=0:raise RuntimeError('Fresh costmap publication timeout at '+str(data['t']))
                self.condition.wait(min(remaining,.2))
            stamp=self.costmap_stamps['/local_costmap/costmap']
        values=[data['observation_id'],data['t'],*data['pose'],*data['velocity'],*data['applied'],stamp,*[v for row in data['history'] for v in row]]
        message=Float64MultiArray();message.data=list(map(float,values));self.observation_pub.publish(message)
        self.observations.append(dict(id=data['observation_id'],t=data['t'],pose=data['pose'],velocity=data['velocity'],
                                      applied=data['applied'],history=data['history'],costmap_stamp=stamp,release_ns=time.monotonic_ns()))

    def synchronous_command(self):
        data=self.last_observation;key=int(data['observation_id']) if data else 0
        deadline=time.monotonic()+8.
        with self.condition:
            while key not in self.results and self.state in ['active','requesting']:
                remaining=deadline-time.monotonic()
                if remaining<=0:raise RuntimeError('Fresh optimizer result timeout for observation '+str(key))
                self.condition.wait(min(remaining,.2))
            if self.state not in ['active','requesting']:
                self.last_sync_kind=self.state;return [0.,0.,0.],key,None
            result=self.results.get(key)
            if result is None:raise RuntimeError('Active control without matching observation result')
            if int(result[5])==3:raise RuntimeError('Controller exception for observation '+str(key))
            assert abs(result[1]-data['t'])<1e-8
            assert max(abs(x-y) for x,y in zip(result[6:9],data['pose']))<1e-6
            self.last_sync_kind='fresh';return result[2:5],key,result

    def goal(self, xy):
        if not self.client.server_is_ready(): return False
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = timestamp(self.t)
        goal.pose.pose.position.x, goal.pose.pose.position.y = xy
        goal.pose.pose.orientation.w = 1.
        self.state = 'requesting'
        self.goal_epoch+=1;epoch=self.goal_epoch
        self.goal_pending_old=bool(self.last_observation and int(self.last_observation['observation_id']) in self.results)
        self.error_code=None;self.error_message='';self.command=[0.,0.,0.]
        self.client.send_goal_async(goal).add_done_callback(lambda future:self.accepted(future,epoch))
        return True

    def accepted(self, future, epoch=None):
        if epoch is not None and epoch!=self.goal_epoch:return
        handle = future.result()
        self.goal_handle = handle
        if not handle.accepted:
            self.state = 'rejected'
            with self.condition:self.condition.notify_all()
            return
        self.state = 'active'
        with self.condition:self.condition.notify_all()
        handle.get_result_async().add_done_callback(lambda future:self.finished(future,epoch))

    def finished(self, future,epoch=None):
        if epoch is not None and epoch!=self.goal_epoch:return
        response = future.result()
        status = response.status
        self.error_code = getattr(response.result, 'error_code', None)
        self.error_message = getattr(response.result, 'error_msg', '')
        self.state = {4: 'succeeded', 5: 'canceled', 6: 'aborted'}.get(status, str(status))
        self.command = [0., 0., 0.]
        with self.condition:self.condition.notify_all()


rclpy.init()
adapter = Adapter()
threading.Thread(target=rclpy.spin, args=(adapter,), daemon=True).start()


class Handler(socketserver.StreamRequestHandler):
    def handle(self):
        for line in self.rfile:
            data = json.loads(line)
            wait_start=time.perf_counter()
            if data['type'] == 'step':
                adapter.publish(data)
                adapter.release_observation()
            elif data['type'] == 'goal':
                adapter.goal(data['xy'])
                if not adapter.goal_pending_old:adapter.release_observation()
            elif data['type'] == 'save':
                Path('/workspace/results').mkdir(exist_ok=True)
                Path('/workspace/results/'+data['name']+'_sync.json').write_text(json.dumps(dict(observations=adapter.observations,results=adapter.result_events,duplicate_results=adapter.duplicate_results,probe_events=adapter.probe_events)))
                Path('/workspace/results/'+data['name']+'_commands.json').write_text(json.dumps(adapter.command_events))
                Path('/workspace/results/' + data['name'] + '_paths.json').write_text(json.dumps(adapter.paths))
                Path('/workspace/results/'+data['name']+'_critic.json').write_text(json.dumps(adapter.critic_diagnostics))
                with gzip.open('/workspace/results/'+data['name']+'_costmaps.jsonl.gz','wt') as f:
                    for row in adapter.costmaps:f.write(json.dumps(row)+'\n')
            if data['type']=='goal' and adapter.goal_pending_old:
                command,sequence,result=[0.,0.,0.],adapter.last_observation['observation_id'],None
                adapter.last_sync_kind='new_goal_pending_fresh_observation'
            elif data['type'] in ['step','goal']:command,sequence,result=adapter.synchronous_command()
            else:command,sequence,result=[0.,0.,0.],0,None
            if os.getenv('GO2_DUPLICATE_PROBE')=='1' and adapter.last_sync_kind=='fresh' and not adapter.probe_events and sequence>=35:
                observation=adapter.observations[-1]
                msg=Float64MultiArray();msg.data=list(map(float,[observation['id'],observation['t'],*observation['pose'],*observation['velocity'],*observation['applied'],observation['costmap_stamp'],*[v for row in observation['history'] for v in row]]))
                before=len(adapter.result_events)
                for _ in range(3):adapter.observation_pub.publish(msg)
                time.sleep(.35)
                adapter.probe_events.append(dict(id=sequence,repeated_packets=3,paused_wall_s=.35,results_before=before,results_after=len(adapter.result_events)))
            reply = {'sync_observation_id':sequence,'sync_kind':adapter.last_sync_kind,'sync_result':result,
                     'critic':adapter.latest_critic,'command_sequence':sequence,'command_age_sim_s':0.,
                     'wait_wall_ms':(time.perf_counter()-wait_start)*1000,'command': command, 'state': adapter.state,
                     'ready': adapter.client.server_is_ready(), 'path_count': len(adapter.paths),
                     'path': adapter.paths[-1]['points'] if adapter.paths else [],
                     'error_code': adapter.error_code, 'error_message': adapter.error_message}
            self.wfile.write((json.dumps(reply) + '\n').encode())
            self.wfile.flush()


class Server(socketserver.ThreadingTCPServer):
    allow_reuse_address = True


print('GO2_NAV_ADAPTER_READY port=' + str(BRIDGE_PORT) + ' localhost-only ROS', flush=True)
with Server(('0.0.0.0', BRIDGE_PORT), Handler) as server:
    server.serve_forever()
