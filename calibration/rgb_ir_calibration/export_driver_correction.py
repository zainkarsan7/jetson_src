#!/usr/bin/env python3
"""Export the validated extrinsics-only candidate; never fit or deploy here."""
import argparse
import json
from pathlib import Path
import numpy as np


def export(source, destination):
    models = json.loads(Path(source).read_text())['candidates']
    old, new = models['factory'], models['extrinsics_only']
    for key in ('Ki', 'Kr', 'Di', 'Dr'):
        if not np.array_equal(old[key], new[key]):
            raise ValueError('Extrinsics-only export cannot change intrinsics: ' + key)
    lines = ['%YAML:1.0', '---',
             '# Candidate only: production default remains disabled.',
             'schema_version: 1', 'id: "charuco_rgb_ir_20261202_extrinsics_only_train01_12"',
             'direction: "rgb_from_depth"', 'depth_mode: "NFOV_UNBINNED"',
             'color_resolution: "720P"']
    def array(name, value):
        lines.append(name + ': [ ' + ', '.join(format(float(x), '.17g')
                     for x in np.asarray(value).reshape(-1)) + ' ]')
    for name, suffix, size in [('depth', 'i', (640, 576)), ('rgb', 'r', (1280, 720))]:
        k = np.asarray(old['K' + suffix]).reshape(3, 3)
        lines.extend([f'{name}_width: {size[0]}', f'{name}_height: {size[1]}'])
        array(name + '_intrinsics', [k[0, 0], k[1, 1], k[0, 2], k[1, 2]] + old['D' + suffix])
    for prefix, model in [('factory_rgb_from_depth', old), ('rgb_from_depth', new)]:
        array(prefix + '_rotation', model['R'])
        array(prefix + '_translation_m', model['t'])
    Path(destination).write_text('\n'.join(lines) + '\n')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('candidate_json')
    parser.add_argument('output_yaml')
    args = parser.parse_args()
    export(args.candidate_json, args.output_yaml)
