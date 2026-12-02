#!/usr/bin/python3
"""Open a saved foundation_four sample in RViz, with one RGB point display per pair."""
import argparse
from array import array
import json
import os
from pathlib import Path
import subprocess
import tempfile

import numpy as np
import rclpy
import yaml
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField


PAIRS = ('left-right', 'right-bright', 'bright-bleft', 'bleft-left')


def cloud_message(folder, stamp):
    # These PLY files are the packed, little-endian output of foundation_cloud.py.
    with (folder / 'cloud.ply').open('rb') as stream:
        header = []
        for line in stream:
            if line.strip() == b'end_header':
                break
            header.append(line.decode('ascii').strip())
        fields = [line for line in header if line.startswith('property ')]
        expected = ['property float ' + axis for axis in 'xyz']
        expected += ['property uchar ' + channel for channel in ('red', 'green', 'blue')]
        if 'format binary_little_endian 1.0' not in header or fields != expected:
            raise ValueError(f'Unsupported point format in {folder}')
        count = int(next(line for line in header if line.startswith('element vertex ')).split()[-1])
        vertices = np.fromfile(stream, dtype=[('xyz', '<f4', 3), ('rgb', 'u1', 3)])
    if len(vertices) != count:
        raise ValueError(f'Incorrect point count in {folder}')
    info = json.loads((folder / 'pair.json').read_text())
    if info['stamp_ns'] != stamp:
        raise ValueError(f'Frame timestamp mismatch in {folder}')
    transform = np.asarray(info['T_imu_virtual_left'], dtype=np.float64)
    packed = np.empty(count, dtype=[('xyz', '<f4', 3), ('rgb', '<u4')])
    packed['xyz'] = vertices['xyz'] @ transform[:3, :3].T + transform[:3, 3]
    r, g, b = vertices['rgb'].astype(np.uint32).T
    packed['rgb'] = (r << 16) | (g << 8) | b

    return packed_message(packed, stamp)


def packed_message(packed, stamp):
    count = len(packed)
    msg = PointCloud2()
    msg.header.frame_id = 'imu'
    if stamp is not None:
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 10**9)
    msg.height, msg.width = 1, count
    msg.fields = [PointField(name=name, offset=i*4, datatype=PointField.FLOAT32, count=1)
                  for i, name in enumerate(('x', 'y', 'z', 'rgb'))]
    msg.point_step, msg.row_step = 16, count * 16
    msg.is_dense = bool(np.isfinite(packed['xyz']).all())
    payload = array("B")
    payload.frombytes(memoryview(packed).cast("B"))
    msg.data = payload
    return msg


def rviz_config(topics):
    displays = [{'Class': 'rviz_default_plugins/Grid', 'Name': 'Grid (0.25 m)', 'Enabled': True,
                 'Cell Size': 0.25, 'Plane Cell Count': 20, 'Alpha': 0.22}]
    for name, topic in zip(PAIRS, topics):
        displays.append({'Class': 'rviz_default_plugins/PointCloud2', 'Name': name, 'Enabled': True,
                         'Topic': {'Value': topic, 'Durability Policy': 'Transient Local',
                                   'Reliability Policy': 'Reliable', 'Depth': 1},
                         'Color Transformer': 'RGB8', 'Position Transformer': 'XYZ',
                         'Style': 'Points', 'Size (Pixels)': 2, 'Decay Time': 0})
    return {'Panels': [{'Class': 'rviz_common/Displays', 'Name': 'Displays'}],
            'Visualization Manager': {'Global Options': {'Fixed Frame': 'imu'}, 'Displays': displays,
                                      'Tools': [{'Class': 'rviz_default_plugins/Interact'}],
                                      'Views': {'Current': {'Class': 'rviz_default_plugins/Orbit',
                                                            'Distance': 3.0, 'Pitch': 0.6, 'Yaw': 0.8}}}}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path, help='Path to a foundation_four result')
    folder = parser.parse_args().folder.resolve()
    stamp = json.loads((folder / 'metrics.json').read_text())['stamp_ns']
    messages = [cloud_message(folder / name, stamp) for name in PAIRS]
    base = f'/seeker/foundation_four/view_{os.getpid()}'
    topics = [f"{base}/{name.replace('-', '_')}" for name in PAIRS]
    rclpy.init()
    node = rclpy.create_node(f'seeker_four_clouds_{os.getpid()}')
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)
    try:
        pubs = [node.create_publisher(PointCloud2, topic, qos) for topic in topics]
        for name, pub, msg in zip(PAIRS, pubs, messages):
            pub.publish(msg)
            print(f'{name}: {msg.width:,} points in imu', flush=True)
        with tempfile.TemporaryDirectory(prefix='seeker-rviz-') as temp:
            config = Path(temp) / 'Seeker-four-clouds.rviz'
            config.write_text(yaml.safe_dump(rviz_config(topics), sort_keys=False))
            rviz = subprocess.Popen(['rviz2', '-d', str(config)])
            try:
                while rclpy.ok() and rviz.poll() is None:
                    rclpy.spin_once(node, timeout_sec=0.3)
            finally:
                if rviz.poll() is None:
                    rviz.terminate()
                rviz.wait()
            if rviz.returncode > 0:
                raise SystemExit(rviz.returncode)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
