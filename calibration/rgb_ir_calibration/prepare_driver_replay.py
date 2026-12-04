#!/usr/bin/env python3
"""Generate independent expected SDK output from saved native depth, no hardware."""
import argparse
import json
from pathlib import Path
import numpy as np
from cloud_core import load_models
from evaluate_offline import camera_points, fixed_depth_pixels


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('session',type=Path)
    p.add_argument('candidate_json',type=Path)
    p.add_argument('output',type=Path)
    args=p.parse_args();models=load_models(args.candidate_json);rows=[];frames=[]
    for path in sorted(args.session.glob('capture_*/frame_*.json')):
        if path.name.endswith('_comparison.json'): continue
        meta=json.loads(path.read_text())
        pixels,z=fixed_depth_pixels(path,meta)
        # Spread across the board, including edges; deterministic, no residual selection.
        index=np.linspace(0,len(z)-1,min(1000,len(z)),dtype=int)
        pixels,z=pixels[index],z[index]
        native=camera_points(pixels,z,models['factory']['Ki'],models['factory']['Di'])
        columns=[pixels,z[:,None]]
        for name in ('factory','extrinsics_only'):
            model=models[name];columns.append(native @ model['R'].T + model['t'])
        rows.append(np.hstack(columns));frames.append(str(path))
    if not rows: raise ValueError('No saved native frames')
    np.savetxt(args.output,np.vstack(rows),fmt='%.12g')
    args.output.with_suffix('.json').write_text(json.dumps(dict(frames=frames,
        rows=sum(map(len,rows)),columns='u v native_z_m factory_xyz_m corrected_xyz_m',
        reference='OpenCV rational unprojection, unchanged native depth, saved fitted extrinsics'),indent=2))
    print('frames=',len(rows),'native_pixels=',sum(map(len,rows)))


if __name__=='__main__': main()
