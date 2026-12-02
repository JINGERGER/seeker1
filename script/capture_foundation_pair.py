#!/usr/bin/env python3
"""Capture the stacked Seeker MJPEG and rectify cam2/cam3 into a horizontal stereo pair."""
import argparse
import hashlib
import json
from pathlib import Path
import time

import cv2
import numpy as np
import yaml


def capture(timeout):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CompressedImage

    rclpy.init()
    node = rclpy.create_node('capture_foundation_pair')
    sample = []
    node.create_subscription(CompressedImage, '/all/compressed', sample.append, qos_profile_sensor_data)
    try:
        deadline = time.monotonic() + timeout
        while not sample and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
        if not sample:
            raise RuntimeError('No /all/compressed frame. Check ROS_DOMAIN_ID and launch with pub_fisheye_raw:=true.')
        msg = sample[0]
        stamp = msg.header.stamp
        return bytes(msg.data), stamp.sec * 10**9 + stamp.nanosec
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def normalized(v):
    return v / np.linalg.norm(v)


def rectification_maps(cameras, size, fov):
    poses = [np.asarray(c['T_imu_cam']) for c in cameras]
    baseline = poses[1][:3, 3] - poses[0][:3, 3]
    x = normalized(baseline)
    forward = poses[0][:3, 2] + poses[1][:3, 2]
    z = normalized(forward - x * (forward @ x))
    rotation = np.column_stack((x, np.cross(z, x), z))
    w, h = size
    f = w / (2 * np.tan(np.deg2rad(fov / 2)))
    K = np.array([[f, 0, (w-1)/2], [0, f, (h-1)/2], [0, 0, 1]])
    v, u = np.indices((h, w))
    rays = np.stack((u, v, np.ones_like(u)), axis=-1) @ np.linalg.inv(K).T @ rotation.T
    rays /= np.linalg.norm(rays, axis=-1, keepdims=True)
    outputs = []
    for c, pose in zip(cameras, poses):
        if c['camera_model'] != 'omni' or c['distortion_model'] != 'radtan':
            raise ValueError('Expected Kalibr omni-radtan calibration')
        X, Y, Z = (rays @ pose[:3, :3]).transpose(2, 0, 1)
        xi, fx, fy, cx, cy = c['intrinsics']
        a, b = X / (Z + xi), Y / (Z + xi)
        k1, k2, p1, p2 = c['distortion_coeffs'][:4]
        r2 = a*a + b*b
        radial = 1 + k1*r2 + k2*r2*r2
        mx = (fx * (a*radial + 2*p1*a*b + p2*(r2 + 2*a*a)) + cx).astype('float32')
        my = (fy * (b*radial + p1*(r2 + 2*b*b) + 2*p2*a*b) + cy).astype('float32')
        iw, ih = c["resolution"]
        valid = (Z > 0) & (mx >= 0) & (mx < iw-1) & (my >= 0) & (my < ih-1)
        outputs.append((mx, my, valid))
    pose = np.eye(4)
    pose[:3, :3] = rotation
    pose[:3, 3] = poses[0][:3, 3]
    return outputs, K, float(np.linalg.norm(baseline)), pose


def apply_map(image, mapping):
    mx, my, valid = mapping
    result = cv2.remap(image, mx, my, cv2.INTER_LINEAR)
    result[~valid] = 0
    return result, valid


def rectify(cameras, raw, size, fov):
    for c, img in zip(cameras, raw):
        if list(img.shape[1::-1]) != c['resolution']:
            raise ValueError(f"Image dimensions {img.shape} disagree with {c['resolution']}")
    maps, k, baseline, pose = rectification_maps(cameras, size, fov)
    return [apply_map(img, m) for img, m in zip(raw, maps)], k, baseline, pose


def epipolar_check(outputs):
    sift = cv2.SIFT_create()
    features = [sift.detectAndCompute(im, mask.astype('uint8') * 255) for im, mask in outputs]
    (left, a), (right, b) = features
    if a is None or b is None or min(len(a), len(b)) < 2:
        return {'matches': 0}
    def ratio_matches(a, b):
        return {(m.queryIdx, m.trainIdx) for m, n in cv2.BFMatcher().knnMatch(a, b, k=2)
                if m.distance < 0.72 * n.distance}
    forward = ratio_matches(a, b)
    reverse = ratio_matches(b, a)
    delta = [np.subtract(left[i].pt, right[j].pt) for i, j in forward if (j, i) in reverse]
    if not delta:
        return {'matches': 0}
    dx, dy = np.array(delta).T
    return {'matches': len(dx), 'median_abs_vertical_px': float(np.median(abs(dy))),
            'p90_abs_vertical_px': float(np.percentile(abs(dy), 90)),
            'positive_disparity_fraction': float(np.mean(dx > 0))}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path, help='New sample directory')
    parser.add_argument('--calib', type=Path)
    parser.add_argument('--stack', type=Path, help='Replay a saved original stacked JPEG')
    parser.add_argument('--fov', type=float, default=68, help='Virtual horizontal FOV in degrees')
    args = parser.parse_args()
    if not 0 < args.fov < 170:
        parser.error('Expected 0 < fov < 170')
    if args.output.exists():
        parser.error('Choose a new output directory')
    if args.calib is None:
        from ament_index_python.packages import get_package_share_directory
        args.calib = Path(get_package_share_directory('seeker'))/'config/seeker_omni_depth/kalibr_cam_chain.yaml'
    calibration = args.calib.read_bytes()
    config = yaml.safe_load(calibration)
    data, stamp = (args.stack.read_bytes(), None) if args.stack else capture(12)
    stack = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
    if stack is None or stack.shape[0] % 4:
        raise ValueError('Invalid stacked JPEG')
    planes = np.split(stack, 4)
    outputs, K, baseline, pose = rectify([config['cam2'], config['cam3']], planes[2:], (480, 288), args.fov)
    info = {'left': 'cam2/bright', 'right': 'cam3/bleft', 'stamp_ns': stamp, 'K': K.tolist(),
            'baseline_m': baseline, 'T_imu_virtual_left': pose.tolist(), 'fov_deg': args.fov,
            'calibration_sha256': hashlib.sha256(calibration).hexdigest(),
            'common_mask_fraction': float(np.mean(outputs[0][1] & outputs[1][1])),
            'epipolar': epipolar_check(outputs)}
    args.output.mkdir(parents=True)
    (args.output/'stack.jpg').write_bytes(data)
    for name, (im, mask) in zip(('left','right'), outputs):
        if not cv2.imwrite(str(args.output/f'{name}.png'), im) or not cv2.imwrite(str(args.output/f'{name}_valid.png'), mask.astype('uint8')*255):
            raise OSError('Could not save rectified pair')
    (args.output/'K.txt').write_text(' '.join(str(x) for x in K.ravel()) + f'\n{baseline}\n')
    (args.output/'pair.json').write_text(json.dumps(info, indent=2)+'\n')
    print(json.dumps(info, indent=2))


if __name__ == '__main__':
    main()
