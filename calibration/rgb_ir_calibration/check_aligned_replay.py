#!/usr/bin/env python3
"""Compare the real SDK's aligned-depth images on the same RGB-board pixels."""
import argparse
import json
from pathlib import Path
import cv2
import numpy as np
from cloud_core import load_models
from evaluate_offline import camera_points, pose, normal_away


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('frame_json',type=Path);p.add_argument('candidates',type=Path)
    p.add_argument('aligned_prefix',type=Path);p.add_argument('output',type=Path)
    args=p.parse_args();meta=json.loads(args.frame_json.read_text())
    model=load_models(args.candidates)['factory']
    r,t=pose(meta,'rgb',model['Kr'],model['Dr']);n=normal_away(r,t)
    border=np.array([[.025,.025,0],[.25,.025,0],[.25,.36,0],[.025,.36,0]],float)
    uv=cv2.projectPoints(border,cv2.Rodrigues(r)[0],t,model['Kr'],model['Dr'])[0].reshape(-1,2)
    mask=np.zeros((720,1280),np.uint8)
    cv2.fillConvexPoly(mask,np.rint(uv).astype(np.int32),1)
    depth={name:np.fromfile(str(args.aligned_prefix)+'_'+name+'.bin',dtype='<u2').reshape(720,1280)*.001
           for name in ('factory','corrected')}
    for z in depth.values():mask &= ((z>.25)&(z<2)).astype(np.uint8)
    y,x=np.nonzero(mask);x,y=x[::3],y[::3]
    if len(x)<1000:raise AssertionError('Insufficient common RGB board pixels')
    result={'pixel_count':len(x),'same_pixels_both_images':True,
            'depth_source':'real SDK depth_image_to_color_camera',
            'projection':'raw RGB K plus unchanged rational D', 'metrics':{}}
    for name,z in depth.items():
        xyz=camera_points(np.column_stack((x,y)).astype(float),z[y,x],model['Kr'],model['Dr'])
        residual=(xyz-t)@n*1000
        result['metrics'][name]={'median_depth_minus_rgb_plane_mm':float(np.median(residual)),
             'p10_mm':float(np.percentile(residual,10)),'p90_mm':float(np.percentile(residual,90))}
    original=abs(result['metrics']['factory']['median_depth_minus_rgb_plane_mm'])
    corrected=abs(result['metrics']['corrected']['median_depth_minus_rgb_plane_mm'])
    assert corrected<original-5, result
    args.output.write_text(json.dumps(result,indent=2));print(json.dumps(result,indent=2))


if __name__=='__main__':main()
