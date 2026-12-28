"""M5 bounded localization validation using one independently calibrated alignment."""
import csv
import hashlib
import json
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseArray, PoseWithCovarianceStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from std_srvs.srv import Empty
from lifecycle_msgs.srv import GetState
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformListener

BASE=Path('/tmp/atlas-m5-final')
OUT=Path('/home/yash_surve/amr_ws/docs/results')
alignment=json.loads((OUT/'m5_map_world_alignment.json').read_text())['world_to_map']
tx,ty,theta=[alignment[k] for k in ['tx_m','ty_m','yaw_rad']]
processes=[]
report={'alignment':alignment,'shutdown':[]}
poses=[]
truth=[]
phases=[]
maps=[]
state={'time':None,'odom':None}
phase='startup'
node=None
pub=None
def stamp(s):
    return s.sec+s.nanosec*1e-9
def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
def wrap(x):
    return (x+math.pi)%(2*math.pi)-math.pi
def start(name,cmd):
    handle=(BASE/(name+'.log')).open('w')
    p=subprocess.Popen(cmd,stdout=handle,stderr=subprocess.STDOUT,start_new_session=True)
    processes.append((name,p,handle))
    return p
def wait_spawn(p):
    deadline=time.monotonic()+30
    while 'Entity creation successful' not in (BASE/'simulation.log').read_text():
        assert time.monotonic()<deadline and p.poll() is None,'spawn timeout'
        time.sleep(.2)
def stop(name,p):
    begin=time.monotonic()
    if p.poll() is None:p.send_signal(signal.SIGINT)
    try:rc=p.wait(timeout=12)
    except subprocess.TimeoutExpired:
        os.killpg(p.pid,signal.SIGINT)
        rc=p.wait(timeout=8)
    report['shutdown'].append(dict(name=name,rc=rc,wall_s=time.monotonic()-begin))
def spin_wall(seconds):
    end=time.monotonic()+seconds
    while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.02)
def command(name,v,w,seconds):
    global phase
    phase=name
    begin=state['time']
    deadline=time.monotonic()+max(15,seconds*3)
    try:
        while state['time']-begin<seconds:
            assert time.monotonic()<deadline,'motion timeout'
            if truth:
                assert abs(truth[-1]['x'])<3.55 and abs(truth[-1]['y'])<.78,'central-aisle motion boundary'
            m=Twist();m.linear.x=float(v);m.angular.z=float(w);pub.publish(m)
            rclpy.spin_once(node,timeout_sec=.025)
    finally:
        settle(name+'_settle',2)
def settle(name,seconds):
    global phase
    phase=name
    end=time.monotonic()+seconds
    last_request=0
    while time.monotonic()<end:
        pub.publish(Twist())
        if time.monotonic()-last_request>.4 and nomotion.service_is_ready():
            nomotion.call_async(Empty.Request());last_request=time.monotonic()
        rclpy.spin_once(node,timeout_sec=.025)
    if state['odom']:
        assert abs(state['odom'].twist.twist.linear.x)<.002
        assert abs(state['odom'].twist.twist.angular.z)<.002
    phases.append(dict(name=name,stamp=state['time'],wall=time.monotonic()))
def initial(name,dx,dy,dyaw):
    global phase
    phase=name
    g=truth[-1]
    m=PoseWithCovarianceStamped()
    m.header.frame_id='map'
    m.header.stamp=node.get_clock().now().to_msg()
    # Explicit timestamp uses the received simulation clock.
    m.header.stamp.sec=int(state['time'])
    m.header.stamp.nanosec=int((state['time']%1)*1e9)
    m.pose.pose.position.x=tx+math.cos(theta)*g['x']-math.sin(theta)*g['y']+dx
    m.pose.pose.position.y=ty+math.sin(theta)*g['x']+math.cos(theta)*g['y']+dy
    a=g['yaw']+theta+dyaw
    m.pose.pose.orientation.z=math.sin(a/2);m.pose.pose.orientation.w=math.cos(a/2)
    m.pose.covariance[0]=.25;m.pose.covariance[7]=.25;m.pose.covariance[35]=.0685389
    initpub.publish(m)
    phases.append(dict(name=name,stamp=state['time'],wall=time.monotonic(),offset=[dx,dy,dyaw]))
def lifecycle():
    result={}
    for name in ['amcl','map_server']:
        client=node.create_client(GetState,'/'+name+'/get_state')
        assert client.wait_for_service(timeout_sec=15), name+' lifecycle unavailable'
        future=client.call_async(GetState.Request())
        rclpy.spin_until_future_complete(node,future,timeout_sec=15)
        assert future.done(), name+' lifecycle response timeout'
        result[name]=future.result().current_state.label+' ['+str(future.result().current_state.id)+']'
        node.destroy_client(client)
    return result

try:
    sim=start('simulation',['ros2','launch','amr_simulation','simulation.launch.py','world:=warehouse','gui:=false','rviz:=false'])
    wait_spawn(sim)
    loc=start('localization',['ros2','launch','amr_navigation','localization.launch.py'])
    ground=start('ground_truth',['/opt/ros/jazzy/lib/ros_gz_bridge/parameter_bridge','/world/warehouse/pose/info@geometry_msgs/msg/PoseArray[gz.msgs.Pose_V','--ros-args','-r','__node:=m5_ground_truth','-r','/world/warehouse/pose/info:=/m5_ground_truth'])
    rviz=start('rviz',['rviz2','-d','/home/yash_surve/amr_ws/install/amr_navigation/share/amr_navigation/rviz/localization.rviz','--ros-args','-p','use_sim_time:=true'])
    native=subprocess.run(['gz','topic','-e','-t','/world/warehouse/pose/info','-n','1'],capture_output=True,text=True,timeout=8).stdout
    idx=re.findall(r'pose\s*{\s*name:\s*"([^"]+)"',native).index('atlas')
    rclpy.init()
    node=rclpy.create_node('m5_validation')
    pub=node.create_publisher(Twist,'/cmd_vel',10)
    initpub=node.create_publisher(PoseWithCovarianceStamped,'/initialpose',10)
    nomotion=node.create_client(Empty,'/request_nomotion_update')
    buf=Buffer();listener=TransformListener(buf,node)
    edges={}
    def gt(m):
        p=m.poses[idx]
        truth.append(dict(stamp=stamp(m.header.stamp),x=p.position.x,y=p.position.y,yaw=yaw(p.orientation)))
    def estimate(m):
        c=m.pose.covariance;p=m.pose.pose
        poses.append(dict(stamp=stamp(m.header.stamp),receipt_wall=time.monotonic(),phase=phase,x=p.position.x,y=p.position.y,yaw=yaw(p.orientation),cov_x=c[0],cov_y=c[7],cov_yaw=c[35]))
    def map_cb(m):
        maps.append(dict(hash=hashlib.sha256(bytes((x+1 for x in m.data))).hexdigest(),width=m.info.width,height=m.info.height,origin=[m.info.origin.position.x,m.info.origin.position.y],resolution=m.info.resolution))
    def tf(m):
        for t in m.transforms:edges.setdefault(t.child_frame_id,set()).add(t.header.frame_id)
    node.create_subscription(Clock,'/clock',lambda m:state.update(time=stamp(m.clock)),10)
    node.create_subscription(Odometry,'/odom',lambda m:state.update(odom=m),qos_profile_sensor_data)
    node.create_subscription(PoseArray,'/m5_ground_truth',gt,qos_profile_sensor_data)
    node.create_subscription(PoseWithCovarianceStamped,'/amcl_pose',estimate,QoSProfile(depth=100,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    mapq=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(OccupancyGrid,'/map',map_cb,mapq)
    node.create_subscription(TFMessage,'/tf',tf,100)
    node.create_subscription(TFMessage,'/tf_static',tf,QoSProfile(depth=10,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    end=time.monotonic()+25
    while not (truth and maps and state['time'] and initpub.get_subscription_count()):
        assert time.monotonic()<end,'input readiness timeout'
        rclpy.spin_once(node,timeout_sec=.05)
    report['lifecycle']=lifecycle()
    report['nodes']=node.get_node_names()
    assert all('active [3]' in x for x in report['lifecycle'].values())
    assert not any('slam_toolbox' in x for x in report['nodes'])
    report['scan_publishers']=[(x.node_name,str(x.qos_profile.reliability)) for x in node.get_publishers_info_by_topic('/scan')]
    report['scan_subscribers']=[(x.node_name,str(x.qos_profile.reliability)) for x in node.get_subscriptions_info_by_topic('/scan')]
    report['map_publishers']=[x.node_name for x in node.get_publishers_info_by_topic('/map')]
    initial('stationary_init',.15,-.10,.17)
    settle('stationary_convergence',8)
    command('nudge_forward',.15,0,1.34)
    command('nudge_turn',0,.5,.5)
    command('heading_restore',0,-.5,.5)
    command('straight',.20,0,10)
    command('turn_90',0,.5,math.pi)
    command('turn_180',0,.5,2*math.pi)
    command('combined',.15,.5,2)
    initial('incorrect_initialpose',.40,0,.40)
    settle('recovery_stationary',5)
    command('recovery_turn',0,.5,3)
    command('recovery_reverse',-.15,0,3)
    settle('recovery_final',4)
    for i in range(2):
        stop('localization_restart_'+str(i),loc)
        loc=start('localization_restart_'+str(i),['ros2','launch','amr_navigation','localization.launch.py'])
        spin_wall(5)
        report['restart_lifecycle_'+str(i)]=lifecycle()
        initial('restart_init_'+str(i),.15,-.1,.17)
        settle('restart_'+str(i),7)
    report['tf_parents']={k:sorted(v) for k,v in edges.items()}
    report['tf_publishers']=[x.node_name for x in node.get_publishers_info_by_topic('/tf')]
    report['map_laser_tf']=str(buf.lookup_transform('map','laser_link',rclpy.time.Time()).transform)
    report['particle_subscribers']=[x.node_name for x in node.get_subscriptions_info_by_topic('/particle_cloud')]
    report['amcl_pose_subscribers']=[x.node_name for x in node.get_subscriptions_info_by_topic('/amcl_pose')]
    # A fresh transient-local subscription verifies the map bytes remain unchanged.
    node.create_subscription(OccupancyGrid,'/map',map_cb,mapq);spin_wall(1)
finally:
    if node:
        try:settle('final_zero',1)
        except Exception as e:report['stop_error']=str(e)
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
    for name,p,handle in reversed(processes):
        if p.poll() is None:stop(name,p)
        handle.close()
    for name,data in [('amcl',poses),('ground_truth',truth)]:
        if data:
            with (OUT/f'm5_{name}_measurements.csv').open('w') as f:
                w=csv.DictWriter(f,fieldnames=data[0]);w.writeheader();w.writerows(data)
    report['phases']=phases;report['maps']=maps
    (OUT/'m5_validation_runtime.json').write_text(json.dumps(report,indent=2))
    print(json.dumps(report),flush=True)
