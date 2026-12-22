"""Run with a free ROS_DOMAIN_ID and localhost discovery, after sourcing install."""
import json
import math
import os
import signal
import subprocess
import time

import rclpy
from std_msgs.msg import String, Bool, Float64MultiArray
from sensor_msgs.msg import Imu
from geometry_msgs.msg import TransformStamped


def run(mode, source):
    print('Testing',mode,source,flush=True)
    proc = subprocess.Popen(['ros2','launch','robocon_map','field.launch.py',
        'mode:='+mode,'source:='+source,'arm:=dynamic' if mode=='live' else 'arm:=fixed'],
        start_new_session=True,env=dict(os.environ,QT_QPA_PLATFORM='offscreen'))
    n = rclpy.create_node('field_check')
    try:
        state = {}
        n.create_subscription(String,'/robocon_map/state',lambda m:state.update(json.loads(m.data)),1)
        cmd = n.create_publisher(String,'/robocon_map/command',10)
        imu = n.create_publisher(Imu,'/imu/data_raw',10)
        mount = n.create_publisher(TransformStamped,'/robocon_map/camera_mount',10)
        matrix = n.create_publisher(Float64MultiArray,'/rgbd_cube_and_tower_free/object_matrix',10)
        det = n.create_publisher(String,'/rgbd_cube_and_tower_free/detections',10)
        button = n.create_publisher(Bool,'/robocon_map/start',1)

        def wait(condition,limit=5.):
            end=time.monotonic()+limit
            while not condition():
                assert time.monotonic()<end and proc.poll() is None, state
                if mode=='live':
                    m=Imu()
                    m.header.stamp=n.get_clock().now().to_msg()
                    m.orientation.w=1.
                    m.linear_acceleration.z=-9.81
                    imu.publish(m)
                    tf=TransformStamped()
                    tf.header.stamp=m.header.stamp
                    tf.header.frame_id='base_link'
                    tf.child_frame_id='camera_link'
                    tf.transform.rotation.w=1.
                    tf.transform.translation.x=.2
                    mount.publish(tf)
                    if source=='matrix':
                        matrix.publish(Float64MultiArray(data=[1.,1.,math.pi/2]))
                    else:
                        ts = m.header.stamp
                        det.publish(String(data=json.dumps(dict(
                            stamp=dict(sec=ts.sec,nanosec=ts.nanosec),frame_id='camera_optical',
                            objects=[dict(centroid=[0,0,1],confidence=.9,color='red')]))))
                rclpy.spin_once(n,timeout_sec=.01)
        wait(lambda:state.get('ready') and button.get_subscription_count() and cmd.get_subscription_count())
        assert state['state']=='standby' and not state['objects']
        button.publish(Bool(data=True))
        wait(lambda: state.get('objects') and state['objects'][0]['confirmed'])
        if mode=='live':
            assert abs(state['objects'][0]['y']-1.55)<.01,state
        else:
            cmd.publish(String(data='forward'))
            wait(lambda:state['pose'][1]>.835 and not state['busy'])
            assert abs(state['pose'][1]-.85)<.03
            cmd.publish(String(data='right'))
            wait(lambda: abs(state['pose'][3]-math.pi/4)<.0001 and not state['busy'])
            print('pose',state['pose'],'tracks',len(state['objects']),'Hz',state['hz'],state['fps'],flush=True)
            if source=='detections':
                assert abs(state['objects'][0]['y']-1.75)<.025
        cmd.publish(String(data='pause'))
        wait(lambda: state['state']=='paused')
        cmd.publish(String(data='select B3'))
        wait(lambda:state['start']=='B3')
        cmd.publish(String(data='retry'))
        wait(lambda:state['state']=='running' and state['pose'][2]==.6)
        assert state['objects']
        cmd.publish(String(data='reset'))
        wait(lambda:state['state']=='standby' and not state['objects'])
        print('PASS',mode,source,flush=True)
    finally:
        n.destroy_node()
        if proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            proc.wait(timeout=8)


if __name__=='__main__':
    assert os.environ.get('ROS_DOMAIN_ID','0')!='0'
    assert os.environ.get('ROS_LOCALHOST_ONLY')=='1'
    rclpy.init()
    try:
        run('sim','detections')
        run('sim','matrix')
        run('live','matrix')
        run('live','detections')
    finally:
        rclpy.try_shutdown()
