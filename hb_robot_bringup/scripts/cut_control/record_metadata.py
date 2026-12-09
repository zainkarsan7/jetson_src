#!/usr/bin/env python3
"""Filesystem-only recording context and coverage; no ROS calls or sensor subscriptions."""
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import sys
import time

import yaml

CONTINUOUS = ['/k4a/rgbd', '/k4a/rgb/image_raw', '/k4a/rgb/image_raw/compressed',
              '/k4a/depth_to_rgb/image_raw', '/hb_robot_lidar/cloud',
              '/monitored_planning_scene', '/planning_scene_world']
CONFIGS = {'hb_robot_skills': ['config/*.yaml'],
           'hb_robot_bringup': ['launch/skills.launch.py', 'launch/hb_robot_bt.launch.xml'],
           'hb_robot_moveit_config': ['config/hb_robot.srdf', 'config/joint_limits.yaml',
                                      'config/pilz_cartesian_limits.yaml'],
           'hb_robot_task_planner': ['behavior_trees/*.xml'],
           'hb_robot_hardware': ['config/*.yaml'], 'hb_robot_baumer': ['config/*.yaml']}


def save_json(path, value):
    path.write_text(json.dumps(value, indent=2) + '\n')


def check(directory):
    regex = re.compile((directory / 'topics.regex').read_text().strip())
    expected = json.loads((directory / 'expected_topics.json').read_text())
    qos = yaml.safe_load((directory / 'record_qos.yaml').read_text())
    for topic in set(expected) | set(qos):
        if not regex.fullmatch(topic):
            raise ValueError('Excluded required topic: ' + topic)
    for topic in CONTINUOUS:
        if regex.fullmatch(topic):
            raise ValueError('Unexpected continuous feed: ' + topic)
    for topic in ['/inspect_cut_server/diagnostics/pixel_overlay/compressed',
                  '/inspect_cut_server/diagnostics/geometric_pixel_overlay/compressed',
                  '/kerf_identification/pixel_overlay/compressed']:
        assert qos[topic]['reliability'] == 'best_effort'
        assert qos[topic]['durability'] == 'transient_local'
    print('Recorder configuration valid; cut/kerf diagnostics included; continuous RGB-D/LiDAR excluded.')


def parameter_values(document, wanted):
    found = []
    if isinstance(document, dict):
        for key, value in document.items():
            if key == wanted and isinstance(value, str) and value:
                found.append(value)
            found.extend(parameter_values(value, wanted))
    return found


def snapshot(directory, phase, workspace=None, proc=Path('/proc')):
    workspace = workspace or Path.home() / 'ros2_pac_ws'
    saved = directory / 'configuration' / phase
    saved.mkdir(parents=True, exist_ok=True)
    manifest, processes, errors = [], [], []
    log_dirs = {str(Path.home() / '.ros/kerf_diagnostics')}
    bt_files = set()

    def copy(source, destination):
        try:
            destination.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(source, destination)
            manifest.append({'source': str(source), 'saved': str(destination.relative_to(directory)),
                             'sha256': hashlib.sha256(destination.read_bytes()).hexdigest()})
        except OSError as error:
            errors.append(str(source) + ': ' + str(error))

    for package, patterns in CONFIGS.items():
        share = workspace / 'install' / package / 'share' / package
        for pattern in patterns:
            for source in share.glob(pattern):
                if source.is_file():
                    copy(source, saved / 'installed' / package / source.relative_to(share))
    # Preserve launch-generated parameter files, including effective overrides,
    # robot_description and robot_description_semantic, without service requests.
    for process in proc.iterdir():
        if not process.name.isdigit():
            continue
        try:
            args = [x.decode() for x in (process / 'cmdline').read_bytes().split(b'\0') if x]
            if not args or not any('/' + package + '/' in arg for arg in args
                                   for package in ['hb_robot_skills', 'hb_robot_task_planner',
                                                   'hb_robot_hardware', 'hb_robot_baumer',
                                                   'azure_kinect_ros2_driver_codex']):
                continue
            processes.append({'pid': int(process.name), 'argv': args})
            files = [args[i+1] for i, arg in enumerate(args[:-1]) if arg == '--params-file']
            files += [arg.split('=', 1)[1] for arg in args if arg.startswith('--params-file=')]
            for i, name in enumerate(files):
                source = Path(name)
                copy(source, saved / 'runtime' / process.name / (str(i) + '_' + source.name))
                document = yaml.safe_load(source.read_text())
                log_dirs.update(parameter_values(document, 'kerf_diagnostics_directory'))
                bt_files.update(parameter_values(document, 'bt_log_path'))
        except (OSError, UnicodeError, yaml.YAMLError) as error:
            errors.append('pid=' + process.name + ': ' + str(error))
    info = {'captured_ns': time.time_ns(), 'files': manifest, 'processes': processes,
            'kerf_directories': sorted(log_dirs), 'bt_files': sorted(bt_files), 'errors': errors}
    save_json(saved / 'manifest.json', info)
    return info


def prepare(directory):
    save_json(directory / 'run.json', {'started_ns': time.time_ns(),
              'environment': {k: os.environ.get(k, '') for k in
                              ['ROS_DISTRO', 'ROS_DOMAIN_ID', 'RMW_IMPLEMENTATION',
                               'ROS_LOCALHOST_ONLY', 'FASTRTPS_DEFAULT_PROFILES_FILE']},
              'note': 'ROS bag event history starts at recorder subscription; latched samples may predate it.'})
    snapshot(directory, 'start')


def finalize(directory):
    run_path = directory / 'run.json'
    run = json.loads(run_path.read_text()) if run_path.exists() else {'started_ns': 0}
    current = snapshot(directory, 'stop')
    start_path = directory / 'configuration/start/manifest.json'
    start = json.loads(start_path.read_text()) if start_path.exists() else {}
    logs = set(Path(x).expanduser() for x in current['bt_files'] + start.get('bt_files', []))
    for root in set(current['kerf_directories'] + start.get('kerf_directories', [])):
        logs.update(Path(root).expanduser().glob('*.tsv'))
    logs.update(Path('/ssd/data/cut_control_events').glob('*.fbl'))
    copied, errors = [], []
    for source in sorted(logs):
        try:
            if not source.is_file() or source.stat().st_mtime_ns < run['started_ns']:
                continue
            # Separate paths with identical filenames; leave original logs intact.
            key = hashlib.sha256(str(source).encode()).hexdigest()[:10]
            destination = directory / 'event_logs' / (key + '_' + source.name)
            destination.parent.mkdir(exist_ok=True)
            shutil.copy2(source, destination)
            copied.append({'source': str(source), 'saved': str(destination.relative_to(directory)),
                           'bytes': destination.stat().st_size})
        except OSError as error:
            errors.append(str(source) + ': ' + str(error))
    save_json(directory / 'event_logs.json', {'copied': copied, 'errors': errors,
              'note': 'Snapshots at recorder stop; files still written by a running BT may be incomplete.'})
    metadata_path = directory / 'bag/metadata.yaml'
    metadata = yaml.safe_load(metadata_path.read_text()) if metadata_path.exists() else {}
    entries = metadata.get('rosbag2_bagfile_information', {}).get('topics_with_message_count', [])
    counts = {e['topic_metadata']['name']: e['message_count'] for e in entries}
    expected = json.loads((directory / 'expected_topics.json').read_text())
    absent = [topic for topic in expected if not counts.get(topic, 0)]
    coverage = {'bag_metadata_present': metadata_path.exists(), 'message_counts': counts,
                'expected_without_messages': absent,
                'note': 'Zero counts may mean an unused feature or absent publisher. Counts do not prove loss-free delivery.'}
    save_json(directory / 'coverage.json', coverage)
    text = ['Recorded messages by topic:'] + [f'{n:10d} {t}' for t, n in sorted(counts.items())]
    text += ['\nExpected topics without messages (check which features ran):'] + absent
    text += ['\n' + coverage['note'], 'Event logs copied: ' + str(len(copied))]
    (directory / 'coverage.txt').write_text('\n'.join(text) + '\n')
    run['stopped_ns'] = time.time_ns()
    save_json(run_path, run)
    print('Finalized', directory, '; event logs=', len(copied), '; expected topics without messages=', len(absent))


if __name__ == '__main__':
    command, path = sys.argv[1:]
    {'check': check, 'prepare': prepare, 'finalize': finalize}[command](Path(path))
