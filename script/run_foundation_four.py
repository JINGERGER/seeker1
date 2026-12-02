#!/usr/bin/env python3
"""Estimate all four neighbouring stereo pairs from a single saved Seeker frame."""
import argparse
import hashlib
import json
from pathlib import Path
import time

import cv2
import numpy as np
import torch
import yaml

from capture_foundation_pair import rectify
from run_foundation_pair import checked_depth, load_model, save_result


def read_pairs(sample, calibration):
    metadata = json.loads((sample / 'pair.json').read_text())
    data = calibration.read_bytes()
    if hashlib.sha256(data).hexdigest() != metadata['calibration_sha256']:
        raise ValueError('Supply the calibration used to capture this sample with --calib')
    cameras = yaml.safe_load(data)
    stack = cv2.imread(str(sample / 'stack.jpg'))
    if stack is None or stack.shape[0] % 4:
        raise ValueError('Expected an original four-camera JPEG')
    images = np.split(stack, 4)
    pairs = []
    names = ['left', 'right', 'bright', 'bleft']
    for i, name in enumerate(names):
        j = (i + 1) % 4
        frames, k, baseline, pose = rectify(
            [cameras[f'cam{i}'], cameras[f'cam{j}']], [images[i], images[j]],
            (480, 288), metadata['fov_deg'])
        info = dict(left=name, right=names[j], K=k.tolist(), baseline_m=baseline,
                    stamp_ns=metadata['stamp_ns'], T_imu_virtual_left=pose.tolist())
        pairs.append((info, frames))
    return pairs


def batch_tensor(images):
    rgb = np.stack([cv2.cvtColor(im, cv2.COLOR_BGR2RGB) for im in images])
    return torch.from_numpy(rgb).permute(0, 3, 1, 2).contiguous().cuda().float()


@torch.inference_mode()
def process(args):
    started = time.perf_counter()
    pairs = read_pairs(args.sample, args.calib)
    if args.fast:
        from fast_stereo_trt import FastStereoTRT
        fast_model = FastStereoTRT()
    if not args.fast or args.compare:
        model, cfg = load_model(args)
    left = batch_tensor([frames[0][0] for _, frames in pairs])
    right = batch_tensor([frames[1][0] for _, frames in pairs])

    def predict(a, b, mode):
        torch.cuda.synchronize()
        start = time.perf_counter()
        if mode == 'fast':
            result = fast_model(a, b)
        else:
            with torch.autocast(device_type='cuda', dtype=torch.float16):
                results = [model(x, y, iters=16, test_mode=True).float()[:, 0].cpu().numpy()
                           for x, y in zip(a.split(mode), b.split(mode))]
            result = np.concatenate(results)
        return result, time.perf_counter() - start

    def both(mode):
        pred, forward_s = predict(left, right, mode)
        rev, reverse_s = predict(right.flip(-1), left.flip(-1), mode)
        return pred, rev[:, :, ::-1].copy(), {'forward_s': forward_s, 'reverse_s': reverse_s,
                                               'total_s': forward_s + reverse_s}

    target = 'fast' if args.fast else 4
    report = dict(model='Fast-FoundationStereo 20-26-39 TRT FP16' if args.fast else 'FoundationStereo ViT-S',
                  batch_size=4, iterations=4 if args.fast else 16, max_disp=192 if args.fast else cfg.max_disp,
                  stamp_ns=pairs[0][0]['stamp_ns'], pairs={})
    if args.compare:
        reference = 4 if args.fast else 1
        for mode in (reference, target):
            predict(left, right, mode)
        timings = {reference: [], target: []}
        for order in [(reference, target), (target, reference), (reference, target)]:
            for mode in order:
                d, r, timing = both(mode)
                timings[mode].append(timing)
                if mode == reference:
                    ref, ref_reverse = d, r
                else:
                    pred, reverse = d, r
        report['warmed_trials'] = timings
        if args.fast:
            totals = {key: float(np.median([t['total_s'] for t in trials]))
                      for key, trials in timings.items()}
            report['baseline_model'] = 'FoundationStereo ViT-S PyTorch, 16 iterations, max_disp 416'
            report['median_original_bidirectional_s'] = totals[reference]
            report['median_fast_bidirectional_s'] = totals[target]
            report['inference_speedup'] = totals[reference] / totals[target]
    else:
        pred, reverse, report['inference'] = both(target)

    save = args.output or args.sample / ('fast_foundation_four' if args.fast else 'foundation_four')
    previews = []
    for i, (info, frames) in enumerate(pairs):
        (image_l, mask_l), (image_r, mask_r) = frames
        name = f"{info['left']}-{info['right']}"
        depth, valid = checked_depth(pred[i], reverse[i], mask_l, mask_r, info)
        folder = save / name
        preview = save_result(folder, image_l, image_r, pred[i], depth, valid, info)
        previews.append(preview)
        stats = dict(valid_fraction=float(valid.mean()), valid_points=int(valid.sum()))
        if args.compare:
            _, ref_valid = checked_depth(ref[i], ref_reverse[i], mask_l, mask_r, info)
            common = valid & ref_valid
            delta = np.abs(pred[i][common] - ref[i][common])
            stats.update({("original_valid_fraction" if args.fast else "serial_valid_fraction"): float(ref_valid.mean())},
                         median_disparity_difference_px=float(np.median(delta)) if delta.size else None)
        report['pairs'][name] = stats
        (folder / 'pair.json').write_text(json.dumps(info, indent=2) + '\n')
    if not cv2.imwrite(str(save / 'preview.jpg'), np.vstack(previews)):
        raise OSError('Cannot save the four-direction preview')
    report['processing_wall_s'] = time.perf_counter() - started
    (save / 'metrics.json').write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('sample', type=Path)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--calib', type=Path, default=Path(__file__).resolve().parents[1] /
                        'config/seeker_omni_depth/kalibr_cam_chain.yaml')
    parser.add_argument('--repo', type=Path, default=Path.home() / 'FoundationStereo')
    parser.add_argument('--checkpoint', type=Path, default=Path.home() /
                        '.cache/seeker-foundationstereo/pretrained_models/11-33-40/model_best_bp2.safetensors')
    parser.add_argument('--fast', action='store_true', help='Use balanced Fast-FoundationStereo TensorRT FP16')
    parser.add_argument('--compare', action='store_true', help='Benchmark against sequential inference (original) or the original batch-4 model (Fast)')
    process(parser.parse_args())
