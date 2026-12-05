"""Unit tests for ui/server.py: the commands it builds, the paths it accepts and the progress it reads.

    python3 -m unittest discover -s ui/test
"""
import importlib
import json
import os
import sys
import tempfile
import unittest
from pathlib import Path

UI = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(UI))
sys.path.insert(0, str(UI.parent / 'scripts'))

from dual_arm import DUAL_JOINTS  # noqa: E402


class ServerTest(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        os.environ['OMX_CYCLO_DIR'] = cls.tmp.name
        import server
        cls.s = importlib.reload(server)
        cls.ws = Path(cls.tmp.name) / 'docker' / 'workspace'
        (cls.ws / 'lerobot').mkdir(parents=True)
        (cls.ws / 'model' / 'lerobot').mkdir(parents=True)

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def dataset(self, name, names=None, version='v3.0'):
        meta = self.ws / 'lerobot' / name / 'meta'
        meta.mkdir(parents=True, exist_ok=True)
        names = list(DUAL_JOINTS) if names is None else names
        info = {'codebase_version': version, 'total_episodes': 4, 'total_frames': 400, 'fps': 30,
                'robot_type': 'omx_dual',
                'features': {'observation.state': {'names': names}, 'action': {'names': names},
                             'observation.images.top': {}, 'observation.images.side': {}}}
        (meta / 'info.json').write_text(json.dumps(info))
        return f'/workspace/lerobot/{name}'

    def checkpoint(self, model, step='last'):
        pm = self.ws / 'model' / 'lerobot' / model / 'checkpoints' / step / 'pretrained_model'
        pm.mkdir(parents=True, exist_ok=True)
        (pm / 'config.json').write_text('{"type": "act"}')
        (pm / 'train_config.json').write_text(json.dumps({'policy': {'type': 'act'}, 'steps': 100,
                                                          'dataset': {'root': '/workspace/lerobot/x'}}))
        return f'/workspace/model/lerobot/{model}/checkpoints/{step}/pretrained_model'

    # ------------------------------------------------------------ ./omx commands

    CFG = {'sets': ['left', 'right'], 'cameras': ['top', 'side'], 'poses': ['start', 'end', 'wait']}
    OFF = {'arms_up': False}

    def test_start_two_sets_guard_on(self):
        label, args = self.s.omx_command({'cmd': 'start', 'sets': ['right', 'left'], 'guard': True}, self.CFG, self.OFF)
        self.assertEqual(args, ['start', 'left', 'right', '-y', '--guard'])

    def test_start_two_sets_guard_off_is_explicit(self):
        _, args = self.s.omx_command({'cmd': 'start', 'sets': ['left', 'right'], 'no_leader': True}, self.CFG, self.OFF)
        self.assertEqual(args, ['start', 'left', 'right', '-y', '--no-leader', '--no-guard'])

    def test_start_one_set_has_no_guard_flag(self):
        _, args = self.s.omx_command({'cmd': 'start', 'sets': ['left'], 'guard': True, 'no_ui': True}, self.CFG, self.OFF)
        self.assertEqual(args, ['start', 'left', '-y', '--no-ui'])

    def test_start_rejects_unknown_set_and_options(self):
        with self.assertRaises(self.s.BadRequest):
            self.s.omx_command({'cmd': 'start', 'sets': ['left; rm -rf /']}, self.CFG, self.OFF)
        with self.assertRaises(self.s.BadRequest):
            self.s.omx_command({'cmd': 'start', 'sets': []}, self.CFG, self.OFF)
        _, args = self.s.omx_command({'cmd': 'start', 'sets': ['left'], 'extra': '--evil'}, self.CFG, self.OFF)
        self.assertNotIn('--evil', args)

    def test_pose_only_known_names(self):
        self.assertEqual(self.s.omx_command({'cmd': 'pose', 'pose': 'start'}, self.CFG, self.OFF)[1],
                         ['pose', 'start', '-y'])
        with self.assertRaises(self.s.BadRequest):
            self.s.omx_command({'cmd': 'pose', 'pose': 'fly'}, self.CFG, self.OFF)

    def test_joints_only_with_arms_off(self):
        self.assertEqual(self.s.omx_command({'cmd': 'joints'}, self.CFG, self.OFF)[1], ['joints', '--once'])
        with self.assertRaises(self.s.BadRequest):
            self.s.omx_command({'cmd': 'joints'}, self.CFG, {'arms_up': True})

    def test_unknown_command(self):
        for cmd in ('setup', 'ports', 'guard', 'stop', None):
            with self.assertRaises(self.s.BadRequest):
                self.s.omx_command({'cmd': cmd}, self.CFG, self.OFF)

    def test_status_script_does_not_match_itself(self):
        # The status script runs as "sh -s" with the script on standard input, and every pgrep
        # pattern uses [.] so that no command line containing the pattern can match it.
        for line in self.s.STATUS_SCRIPT.splitlines():
            if 'has ' in line and "'" in line:
                self.assertIn('[.]', line)

    # ------------------------------------------------------------ learning

    def test_host_path_stays_in_workspace(self):
        self.assertEqual(self.s.host_path('/workspace/lerobot/a'), self.ws / 'lerobot' / 'a')
        for bad in ('/etc/passwd', '/workspace/../etc', '/workspace/lerobot/../../x', 'lerobot/a', None):
            with self.assertRaises(self.s.BadRequest):
                self.s.host_path(bad)

    def test_train_command(self):
        ds = self.dataset('good')
        kind, label, args, meta = self.s.learn_command(
            {'kind': 'train', 'policy': 'act', 'dataset': ds, 'name': 'act_t1', 'steps': '500', 'val_episodes': '1'})
        self.assertEqual(args, ['learning/train.py', 'act', '--dataset', ds, '--output', '/workspace/model/lerobot/act_t1',
                                '--steps', '500', '--batch-size', '16', '--val-episodes', '1'])
        self.assertEqual(meta['total_steps'], 500)

    def test_train_rejects_bad_names_and_existing_output(self):
        ds = self.dataset('good2')
        for name in ('', '../x', 'a b', '-rf', 'x' * 81):
            with self.assertRaises(self.s.BadRequest):
                self.s.learn_command({'kind': 'train', 'policy': 'act', 'dataset': ds, 'name': name})
        self.checkpoint('taken')
        with self.assertRaises(self.s.BadRequest):
            self.s.learn_command({'kind': 'train', 'policy': 'act', 'dataset': ds, 'name': 'taken'})
        with self.assertRaises(self.s.BadRequest):
            self.s.learn_command({'kind': 'train', 'policy': 'pi0', 'dataset': ds, 'name': 'n'})

    def test_eval_export_synth(self):
        ds = self.dataset('evalds')
        ck = self.checkpoint('m1', '000500')
        _, label, args, _ = self.s.learn_command({'kind': 'eval', 'model': ck, 'dataset': ds})
        self.assertEqual(args[:2], ['learning/offline_eval.py', '--model'])
        self.assertIn('m1/000500', label)
        _, _, args, meta = self.s.learn_command({'kind': 'export', 'model': ck, 'name': 'm1_cyclo'})
        self.assertEqual(meta['output'], '/workspace/model/lerobot/m1_cyclo')
        _, _, args, _ = self.s.learn_command({'kind': 'synth', 'name': 'syn', 'episodes': '3', 'task': 'T2'})
        self.assertEqual(args, ['learning/make_synthetic_dataset.py', '--root', '/workspace/lerobot/syn',
                                '--episodes', '3', '--task', 'T2'])

    def test_scan_flags_wrong_joint_order(self):
        self.dataset('ordered')
        self.dataset('swapped', names=list(reversed(DUAL_JOINTS)))
        self.dataset('old', version='v2.1')
        found = {d['name']: d for d in self.s.scan_datasets()}
        self.assertEqual(found['lerobot/ordered']['problem'], '')
        self.assertEqual(found['lerobot/ordered']['cameras'], ['top', 'side'])
        self.assertNotEqual(found['lerobot/swapped']['problem'], '')
        self.assertIn('v3.0', found['lerobot/old']['problem'])

    def test_scan_models(self):
        self.checkpoint('scanme', '001000')
        self.checkpoint('scanme', 'last')
        m = {x['name']: x for x in self.s.scan_models()}['scanme']
        self.assertEqual([c['name'] for c in m['checkpoints']], ['001000', 'last'])
        self.assertEqual(m['policy'], 'act')

    def test_parse_progress(self):
        lines = [
            '$ python -u learning/train.py act ...',
            'INFO 2026-12-05 ot_train.py:618 step:200 smpl:3K ep:13 epch:0.40 loss:0.712 grdn:12.1 lr:1.0e-05',
            'INFO 2026-12-05 ot_train.py:618 step:400 smpl:6K ep:26 epch:0.80 loss:0.501 grdn:9.8 lr:1.0e-05',
            'INFO 2026-12-05 ot_train.py:618 step:600 smpl:10K ep:40 epch:1.20 loss:0.333 grdn:7.0 lr:1.0e-05',
            '[omx-panel] exit 0',
        ]
        p = self.s.parse_progress(lines)
        self.assertEqual(p['step'], 600)
        self.assertEqual(p['loss'], [[200, 0.712], [400, 0.501], [600, 0.333]])
        self.assertEqual(p['exit'], 0)
        self.assertIsNone(self.s.parse_progress(lines[:2])['exit'])

    def test_long_log_with_progress_bar(self):
        jobs = self.ws / 'omx_ui' / 'jobs'
        jobs.mkdir(parents=True, exist_ok=True)
        jid = '20261205-150000-train'
        (jobs / f'{jid}.json').write_text(json.dumps({'id': jid, 'kind': 'train', 'total_steps': 60000}))
        parts = ['$ python -u learning/train.py act ...\n']
        for step in range(1, 60001):
            parts.append(f'\rTraining:  {step * 100 // 60000}%|#   | {step}/60000 [00:01<00:01, 16.0step/s]')
            if step % 200 == 0:
                parts.append(f'INFO ot_train.py:618 step:{step} smpl:1K ep:1 epch:0.1 loss:{1 / step:.6f} grdn:1\n')
        parts.append('[omx-panel] exit 0\n')
        (jobs / f'{jid}.log').write_text(''.join(parts))
        learn = self.s.Learning()
        d = learn.job(jid, 0)
        self.assertLessEqual(len(d['lines']), self.s.SEND_LINES)
        self.assertLess(d['next'], 400)            # progress bar updates folded into their lines
        self.assertEqual(d['progress']['step'], 60000)
        self.assertEqual(len(d['progress']['loss']), 300)
        self.assertEqual(d['progress']['exit'], 0)
        self.assertEqual(learn.job(jid, d['next'])['lines'], [])
        self.assertIs(learn.read_log(jobs / f'{jid}.log')[0], learn.cache[1])   # unchanged file read once

    def test_parse_progress_reads_the_progress_bar(self):
        lines = ['Training:  98%|█████████▊| 391/400 [00:33<00:00, 16.18step/s]',
                 'INFO step:200 smpl:3K ep:1 epch:0.1 loss:1.0 grdn:1',
                 'Training:  12%|█▏        | 247/2000 [00:20<02:10, 13.4step/s]']
        self.assertEqual(self.s.parse_progress(lines)['step'], 247)


if __name__ == '__main__':
    unittest.main()
