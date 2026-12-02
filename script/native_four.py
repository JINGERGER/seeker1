#!/usr/bin/python3
"""Visualize the Seeker SDK's four 16UC1 disparity streams in the IMU frame."""
import argparse
from pathlib import Path
import subprocess
import tempfile
import time

import cv2
import numpy as np
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy
from sensor_msgs.msg import Image, PointCloud2
import yaml

from capture_foundation_pair import rectification_maps
from view_foundation_four import PAIRS, packed_message, rviz_config

DIRECTIONS = ['front', 'right', 'back', 'left']
CALIB = Path(__file__).resolve().parents[1] / 'config/seeker_omni_depth/kalibr_cam_chain.yaml'


def native_maps():
    """Map the SDK virtual cameras into the same 68-degree views used by Fast."""
    cal = yaml.safe_load(CALIB.read_text())
    out = []
    v, u = np.indices((288, 480), dtype='float32')
    for i in range(4):
        cams = [cal[f'cam{i}'], cal[f'cam{(i+1)%4}']]
        _, k, _, virtual = rectification_maps(cams, (480, 288), 68)
        poses = [np.array(c['T_imu_cam']) for c in cams]
        x = virtual[:3, 0]
        y = np.cross(poses[0][:3, 2], x)
        y /= np.linalg.norm(y)
        native_rot = np.column_stack([x, y, np.cross(x, y)])
        rays = np.stack([(u-k[0,2])/k[0,0], (v-k[1,2])/k[1,1], np.ones_like(u)], axis=-1)
        rays = (rays @ virtual[:3,:3].T).astype('float32')
        native = rays @ native_rot
        mx = (320*native[:,:,0]/native[:,:,2]+320).astype('float32')
        my = (320*native[:,:,1]/native[:,:,2]+240).astype('float32')
        out.append((mx,my,native[:,:,2].astype('float32'),rays,virtual[:3,3]))
    return out


def metric_depth(raw, mapping):
    mx,my,nz,_,_ = mapping
    if raw.shape != (480,640):
        raise ValueError(f'Unexpected native disparity dimensions {raw.shape}')
    d = cv2.remap(raw,mx,my,cv2.INTER_NEAREST)
    valid = (d > 0) & (d <= 192*64) & (nz > 0)
    z = np.full(d.shape,np.nan,dtype='float32')
    z[valid] = (320*.04625*64)/(d[valid]*nz[valid])
    return z


def disparity_array(m):
    if m.encoding.lower()!='16uc1' or m.width!=640 or m.height!=480 or m.step<2*m.width:
        raise ValueError('Expected native 640x480 16UC1 image')
    return np.ndarray((m.height,m.width), dtype='>u2' if m.is_bigendian else '<u2',
                      buffer=m.data,strides=(m.step,2)).astype(np.uint16,copy=False)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--headless', action='store_true')
    args=parser.parse_args()
    mappings=native_maps()
    rclpy.init()
    node=rclpy.create_node('seeker_native_live')
    topics=['/seeker/native_live/'+p.replace('-','_') for p in PAIRS]
    qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    pubs=[node.create_publisher(PointCloud2,t,qos) for t in topics]
    processed=[0]*4

    def publish(i,m):
        z=metric_depth(disparity_array(m),mappings[i])
        valid=np.isfinite(z)
        packed=np.empty(valid.sum(),dtype=[('xyz','<f4',3),('rgb','<u4')])
        packed['xyz']=mappings[i][3][valid]*z[valid,None]+mappings[i][4]
        # Distance colors distinguish the native result from RGB-colored Fast clouds.
        val=np.clip((3-z[valid])/2.8*255,0,255).astype('uint8')
        if len(val):
            b,g,r=cv2.applyColorMap(val.reshape(-1,1),cv2.COLORMAP_TURBO)[:,0].astype(np.uint32).T
            packed['rgb']=(r<<16)|(g<<8)|b
        stamp=m.header.stamp.sec*10**9+m.header.stamp.nanosec
        pubs[i].publish(packed_message(packed,stamp))
        processed[i]+=1

    pending = {}
    last_stamp = -1
    def receive(i, m):
        nonlocal last_stamp
        stamp = m.header.stamp.sec * 10**9 + m.header.stamp.nanosec
        if stamp <= last_stamp:
            return
        group = pending.setdefault(stamp, {})
        group[i] = m
        if len(group) == 4:
            for direction in range(4):
                publish(direction, group[direction])
            last_stamp = stamp
            for t in list(pending):
                if t <= stamp:
                    del pending[t]
        while len(pending) > 6:
            del pending[min(pending)]

    for i,d in enumerate(DIRECTIONS):
        node.create_subscription(Image,'/'+d+'/disparity/image_raw',lambda m,i=i:receive(i,m),3)
    viewer=None
    try:
        with tempfile.TemporaryDirectory(prefix='seeker-native-live-') as tmp:
            if not args.headless:
                p=Path(tmp)/'Seeker-Native-LIVE.rviz'
                p.write_text(yaml.safe_dump(rviz_config(topics),sort_keys=False))
                viewer=subprocess.Popen(['rviz2','-d',str(p)])
            start=time.monotonic()
            while rclpy.ok() and (viewer is None or viewer.poll() is None):
                rclpy.spin_once(node,timeout_sec=.25)
                if time.monotonic()-start>15 and min(processed)==0:
                    raise RuntimeError('Missing native image stream; launch with pub_disparity_img:=true')
    except KeyboardInterrupt:
        pass
    finally:
        if viewer and viewer.poll() is None:
            viewer.terminate();viewer.wait()
        node.destroy_node();rclpy.try_shutdown()


if __name__=='__main__':
    main()
