#!/usr/bin/env python3
"""Continuously publish four synchronized Fast-FoundationStereo clouds in the IMU frame."""
import argparse
from pathlib import Path
import subprocess
import tempfile
import time

import cv2
import numpy as np
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, PointCloud2
import torch
import yaml

from capture_foundation_pair import apply_map, rectification_maps
from fast_stereo_trt import FastStereoTRT
from run_foundation_four import batch_tensor
from run_foundation_pair import checked_depth
from view_foundation_four import PAIRS, packed_message, rviz_config


class LiveStereo:
    def __init__(self, node, fov):
        self.node = node
        self.model = FastStereoTRT()
        source = Path(__file__).resolve().parents[1] / 'config/seeker_omni_depth/kalibr_cam_chain.yaml'
        cameras = yaml.safe_load(source.read_bytes())
        self.shape = tuple(reversed(cameras['cam0']['resolution']))
        self.geometry = []
        self.topics = [f"/seeker/fast_live/{p.replace('-', '_')}" for p in PAIRS]
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pubs = [node.create_publisher(PointCloud2, t, qos) for t in self.topics]
        y, x = np.indices((288, 480), dtype=np.float32)
        for i in range(4):
            pair = [cameras[f'cam{i}'], cameras[f'cam{(i+1)%4}']]
            if any(tuple(reversed(c['resolution'])) != self.shape for c in pair):
                raise ValueError('The four raw planes must share a resolution')
            maps, k, baseline, pose = rectification_maps(pair, (480, 288), fov)
            rays = np.stack(((x-k[0, 2])/k[0, 0], (y-k[1, 2])/k[1, 1], np.ones_like(x)), axis=-1)
            imu_rays = (rays @ pose[:3, :3].T).astype('float32')
            self.geometry.append((maps, dict(K=k, baseline_m=baseline), imu_rays, pose[:3, 3]))
        self.count = 0
        self.last = time.monotonic()
        self.first = True
        # KEEP_LAST(1) bounds camera buffering while this callback is running inference.
        node.create_subscription(CompressedImage, '/all/compressed', self.process,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))

    @torch.inference_mode()
    def process(self, msg):
        stack = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        h, w = self.shape
        if stack is None or stack.shape[:2] != (4*h, w):
            self.node.get_logger().warning('Invalid stacked camera frame', throttle_duration_sec=5)
            return
        raw = np.split(stack, 4)
        left, right = [], []
        for i, (maps, _, _, _) in enumerate(self.geometry):
            left.append(apply_map(raw[i], maps[0])[0])
            right.append(apply_map(raw[(i+1)%4], maps[1])[0])
        a, b = batch_tensor(left), batch_tensor(right)
        disp = self.model(a, b)
        reverse = self.model(b.flip(-1), a.flip(-1))[:, :, ::-1].copy()
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        for i, (maps, info, rays, origin) in enumerate(self.geometry):
            depth, valid = checked_depth(disp[i], reverse[i], maps[0][2], maps[1][2], info)
            packed = np.empty(valid.sum(), dtype=[('xyz', '<f4', 3), ('rgb', '<u4')])
            packed['xyz'] = rays[valid] * depth[valid, None] + origin
            blue, green, red = left[i][valid].astype(np.uint32).T
            packed['rgb'] = (red << 16) | (green << 8) | blue
            self.pubs[i].publish(packed_message(packed, stamp))
        now = time.monotonic()
        if self.first:
            self.node.get_logger().info('First live four-direction frame published')
            self.last, self.first = now, False
        else:
            self.count += 1
            if now - self.last >= 10:
                self.node.get_logger().info(f'Live four-direction update: {self.count/(now-self.last):.2f} Hz')
                self.last, self.count = now, 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--headless', action='store_true')
    parser.add_argument('--fov', type=float, default=68, help='Horizontal FOV of each virtual pair in degrees')
    args = parser.parse_args()
    if not 0 < args.fov < 170:
        parser.error('Expected 0 < fov < 170')
    rclpy.init()
    node = rclpy.create_node('seeker_fast_live')
    viewer = None
    try:
        pipeline = LiveStereo(node, args.fov)
        node.get_logger().info(f"Virtual horizontal FOV: {args.fov:g} degrees per stereo pair")
        with tempfile.TemporaryDirectory(prefix='seeker-fast-live-') as folder:
            if not args.headless:
                cfg = Path(folder) / f'Seeker-Fast-LIVE-{args.fov:g}deg.rviz'
                cfg.write_text(yaml.safe_dump(rviz_config(pipeline.topics), sort_keys=False))
                viewer = subprocess.Popen(['rviz2', '-d', str(cfg)])
            deadline = time.monotonic() + 20
            while rclpy.ok() and (viewer is None or viewer.poll() is None):
                rclpy.spin_once(node, timeout_sec=0.2)
                if pipeline.first and time.monotonic() > deadline:
                    raise RuntimeError('No usable /all/compressed image for 20 s; check camera and ROS domain')
            if viewer and viewer.poll() not in (None, 0):
                raise RuntimeError(f'RViz exited with code {viewer.returncode}')
    except KeyboardInterrupt:
        pass
    finally:
        if viewer and viewer.poll() is None:
            viewer.terminate()
            viewer.wait()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
