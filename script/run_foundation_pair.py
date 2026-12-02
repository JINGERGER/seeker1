#!/usr/bin/env python3
"""Infer metric optical-axis depth from a captured Seeker FoundationStereo pair."""
import argparse
import json
import os
from pathlib import Path
import sys
import time

import cv2
import numpy as np
import torch
from foundation_cloud import write_cloud
from omegaconf import OmegaConf
from safetensors.torch import load_file


def read_image(folder, name, mode):
    array = cv2.imread(str(folder/name), mode)
    if array is None:
        raise ValueError(f'Cannot read {folder/name}')
    return array


def summarize(depth, roi, reference):
    x, y, w, h = roi
    if min(x,y) < 0 or min(w,h) < 1 or x+w > depth.shape[1] or y+h > depth.shape[0]:
        raise ValueError('ROI must fit inside the rectified left image')
    values = depth[y:y+h, x:x+w]
    values = values[np.isfinite(values)]
    result = {'roi_xywh': roi, 'valid_pixels': int(values.size)}
    if values.size:
        z = float(np.median(values))
        result.update(median_z_m=z, p10_z_m=float(np.percentile(values,10)),
                      p90_z_m=float(np.percentile(values,90)))
        if reference is not None:
            result.update(reference_z_m=reference, signed_error_m=z-reference)
    return result


def load_model(args):
    os.environ['FOUNDATION_FULL_CHECKPOINT'] = '1'
    os.environ.setdefault('XFORMERS_DISABLED','1')
    sys.path.insert(0, str(args.repo.resolve()))
    from core.foundation_stereo import FoundationStereo

    cfg = OmegaConf.load(args.checkpoint.parent/'cfg.yaml')
    model = FoundationStereo(cfg)
    model.load_state_dict(load_file(str(args.checkpoint)), strict=True)
    model.eval().cuda()
    return model, cfg


def checked_depth(disparity, reverse, valid_l, valid_r, info):
    h,w = disparity.shape
    y,x = np.indices((h,w), dtype='float32')
    xr = x-disparity
    reverse_sample = cv2.remap(reverse, xr,y,cv2.INTER_LINEAR,borderMode=cv2.BORDER_CONSTANT)
    right_support = cv2.remap(valid_r.astype('float32'),xr,y,cv2.INTER_LINEAR) >= 0.999
    valid = (valid_l & np.isfinite(disparity) & (disparity>0) & (xr>=0) & (xr<w-1)
             & right_support & np.isfinite(reverse_sample) & (reverse_sample>0)
             & (abs(reverse_sample-disparity) <= np.maximum(1.0,0.05*disparity)))
    depth = np.full(disparity.shape,np.nan,dtype='float32')
    depth[valid] = info['K'][0][0] * info['baseline_m'] / disparity[valid]
    return depth, valid


def save_result(save, left, right, disparity, depth, valid, info):
    w = depth.shape[1]
    save.mkdir(parents=True,exist_ok=True)
    np.save(save/'depth_m.npy', depth)
    np.save(save/'disparity_px.npy',disparity)
    write_cloud(save/'cloud.ply', depth, left, info['K'])
    # Fixed visualization range; metric files retain the full valid range.
    display = np.nan_to_num(np.clip((depth-.2)/2.8,0,1),nan=1.0)
    color = cv2.applyColorMap(((1-display)*255).astype('uint8'),cv2.COLORMAP_TURBO)
    color[~valid] = 0
    preview = np.hstack((left,right,color))
    preview = cv2.copyMakeBorder(preview,30,0,0,0,cv2.BORDER_CONSTANT,value=(25,25,25))
    for i,label in enumerate([info["left"], info["right"], "depth Z: red 0.2 m - blue 3 m"]):
        cv2.putText(preview,label,(i*w+8,21),cv2.FONT_HERSHEY_SIMPLEX,.55,(245,245,245),1,cv2.LINE_AA)
    if not cv2.imwrite(str(save/'preview.jpg'),preview) or not cv2.imwrite(str(save/'valid.png'),valid.astype('uint8')*255):
        raise IOError('Could not save visualization')
    return preview


def infer(args):
    model, cfg = load_model(args)
    from core.utils.utils import InputPadder

    folder = args.sample
    info = json.loads((folder/'pair.json').read_text())
    left, right = [read_image(folder,n+'.png',cv2.IMREAD_COLOR) for n in ('left','right')]
    if left.shape != right.shape:
        raise ValueError('Stereo dimensions differ')
    valid_l, valid_r = [read_image(folder,n+'_valid.png',cv2.IMREAD_GRAYSCALE)>0 for n in ('left','right')]
    def tensor(im):
        return torch.from_numpy(cv2.cvtColor(im,cv2.COLOR_BGR2RGB)).permute(2,0,1)[None].contiguous().cuda().float()
    l, r = tensor(left), tensor(right)
    padder = InputPadder(l.shape, divis_by=32, force_square=False)
    def predict(a, b):
        a, b = padder.pad(a, b)
        with torch.autocast(device_type='cuda', dtype=torch.float16):
            disp = model.forward(a, b, iters=args.iters, test_mode=True)
        return padder.unpad(disp.float())[0,0].cpu().numpy()

    def timed(a,b):
        torch.cuda.synchronize()
        start = time.perf_counter()
        result = predict(a,b)
        return result, (time.perf_counter()-start)*1000
    with torch.inference_mode():
        disparity, cold_ms = timed(l, r)
        times = []
        for _ in range(args.runs):
            disparity, ms = timed(l, r)
            times.append(ms)
        rev, reverse_ms = timed(r.flip(-1), l.flip(-1))
    reverse = np.ascontiguousarray(rev[:, ::-1])
    depth, valid = checked_depth(disparity, reverse, valid_l, valid_r, info)
    h, w = depth.shape
    save = args.output or folder/'foundation'
    save_result(save, left, right, disparity, depth, valid, info)
    report={'model':'FoundationStereo', 'encoder':cfg.vit_size, 'iterations':args.iters,
            'resolution_wh':[w,h],'stamp_ns':info['stamp_ns'],'baseline_m':info['baseline_m'],
            'cold_forward_ms':cold_ms,'warm_forward_ms':times,'median_warm_forward_ms':float(np.median(times)),
            'reverse_check_ms':reverse_ms,'valid_fraction':float(valid.mean()),
            'epipolar':info['epipolar'],'roi':summarize(depth,args.roi or [w//2-10,h//2-10,20,20],args.reference_m)}
    (save/'metrics.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('sample',type=Path)
    parser.add_argument('--repo',type=Path,default=Path.home()/'FoundationStereo')
    parser.add_argument('--checkpoint',type=Path,default=Path.home()/'.cache/seeker-foundationstereo/pretrained_models/11-33-40/model_best_bp2.safetensors')
    parser.add_argument('--output',type=Path)
    parser.add_argument('--iters',type=int,default=16)
    parser.add_argument('--runs',type=int,default=3,help='Timed forward passes after warm-up')
    parser.add_argument('--roi',nargs=4,type=int,metavar=('X','Y','W','H'))
    parser.add_argument('--reference-m',type=float,help='Measured Z of a flat target in the ROI, in metres')
    args=parser.parse_args()
    if args.iters<1 or args.runs<1 or (args.reference_m is not None and args.reference_m<=0):
        parser.error('Iterations, repetitions and reference distance must be positive')
    infer(args)
