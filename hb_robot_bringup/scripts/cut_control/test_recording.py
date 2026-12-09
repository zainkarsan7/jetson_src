"""No ROS node or sensor is started: the shell tests use a fake ros2 executable."""
import importlib.util
import json
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time
import unittest
from unittest.mock import patch

import yaml

HERE = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location('record_metadata', HERE / 'record_metadata.py')
meta = importlib.util.module_from_spec(spec)
spec.loader.exec_module(meta)


class RecordingTests(unittest.TestCase):
    def test_runtime_configuration_and_log_paths(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp); proc = root / 'proc/12'; proc.mkdir(parents=True)
            params = root / 'runtime.yaml'
            params.write_text(yaml.safe_dump({'node': {'ros__parameters': {
                'inspection_home_state': 'inspection_haulotte',
                'bt_log_path': '/tmp/test.fbl', 'kerf_diagnostics_directory': '/tmp/kerf'}}}))
            args = ['/workspace/install/hb_robot_skills/lib/hb_robot_skills/inspect_cut_server',
                    '--ros-args', '--params-file', str(params)]
            (proc / 'cmdline').write_bytes(b'\0'.join(x.encode() for x in args) + b'\0')
            out = root / 'run'
            result = meta.snapshot(out, 'start', workspace=root / 'workspace', proc=root / 'proc')
            self.assertIn('/tmp/test.fbl', result['bt_files'])
            self.assertIn('/tmp/kerf', result['kerf_directories'])
            self.assertEqual((out / result['files'][0]['saved']).read_bytes(), params.read_bytes())

    def test_finalize_preserves_new_logs_and_reports_absent_topics(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp); logs = root / 'logs'; logs.mkdir()
            begin = time.time_ns()
            old = logs / 'old.tsv'; old.write_text('old'); os.utime(old, ns=(begin-10**9, begin-10**9))
            fresh = logs / 'new.tsv'; fresh.write_text('P G S'); os.utime(fresh, ns=(begin+1, begin+1))
            fbl = root / 'bt.fbl'; fbl.write_bytes(b'events'); os.utime(fbl, ns=(begin+1, begin+1))
            (root / 'run.json').write_text(json.dumps({'started_ns': begin}))
            (root / 'expected_topics.json').write_text(json.dumps(['/present', '/missing']))
            (root / 'bag').mkdir()
            (root / 'bag/metadata.yaml').write_text(yaml.safe_dump({'rosbag2_bagfile_information': {
                'topics_with_message_count': [{'topic_metadata': {'name': '/present'}, 'message_count': 8}]}}))
            with patch.object(meta, 'snapshot', return_value={'bt_files': [str(fbl)], 'kerf_directories': [str(logs)]}):
                meta.finalize(root)
            report = json.loads((root / 'coverage.json').read_text())
            self.assertEqual(report['expected_without_messages'], ['/missing'])
            copies = json.loads((root / 'event_logs.json').read_text())['copied']
            self.assertEqual({Path(x['source']).name for x in copies}, {'new.tsv', 'bt.fbl'})
            self.assertTrue(fresh.exists()); self.assertTrue(fbl.exists())

    def shell_run(self, interrupt):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp); bin_dir = root / 'bin'; bin_dir.mkdir()
            fake = bin_dir / 'ros2'
            fake.write_text('''#!/usr/bin/env python3
import json,os,signal,sys,time
from pathlib import Path
assert sys.argv[1:3] == ['bag','record']
assert '--include-hidden-topics' in sys.argv
out=Path(sys.argv[sys.argv.index('-o')+1]);out.mkdir()
def finish(*args):
    (out/'metadata.yaml').write_text(json.dumps({'rosbag2_bagfile_information': {'topics_with_message_count': [
        {'topic_metadata': {'name': '/inspect_cut_server/kerf_cloud'}, 'message_count': 8}]}}))
    print('FAKE_RECORDER_CLOSED',flush=True)
    sys.exit(0)
signal.signal(signal.SIGINT,finish)
if os.environ.get('FAKE_INTERRUPT'):
    (out.parent/'fake_ready').write_text('ready')
    while True: time.sleep(.05)
finish()
''')
            fake.chmod(0o755)
            env = dict(os.environ, PATH=str(bin_dir) + ':' + os.environ['PATH'],
                       CUT_CONTROL_OUTPUT_ROOT=str(root / 'output'))
            if interrupt: env['FAKE_INTERRUPT'] = '1'
            process = subprocess.Popen(['bash', str(HERE / 'record_cut_control.sh'), 'script_test'],
                                       env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                       text=True, start_new_session=True)
            try:
                if interrupt:
                    deadline = time.monotonic() + 15
                    while not list(root.glob('output/*/fake_ready')) and time.monotonic() < deadline:
                        if process.poll() is not None: break
                        time.sleep(.05)
                    self.assertTrue(list(root.glob('output/*/fake_ready')))
                    os.killpg(process.pid, signal.SIGINT)
                output, _ = process.communicate(timeout=20)
                self.assertIn(process.returncode, [0, 130], output)
                runs = list((root / 'output').iterdir()); self.assertEqual(len(runs), 1)
                run = runs[0]
                self.assertTrue((run / 'coverage.txt').is_file(), output)
                self.assertIn('FAKE_RECORDER_CLOSED', (run / 'recorder.log').read_text())
                counts = json.loads((run / 'coverage.json').read_text())['message_counts']
                self.assertEqual(counts['/inspect_cut_server/kerf_cloud'], 8)
            finally:
                if process.poll() is None:
                    os.killpg(process.pid, signal.SIGKILL); process.wait()

    @unittest.skipUnless(os.name == 'posix', 'Linux shell signal test')
    def test_normal_recorder_exit_finalizes(self): self.shell_run(False)

    @unittest.skipUnless(os.name == 'posix', 'Linux shell signal test')
    def test_ctrl_c_closes_recorder_before_finalizing(self): self.shell_run(True)


if __name__ == '__main__':
    unittest.main()
