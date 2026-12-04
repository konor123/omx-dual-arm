import os
import subprocess
import sys
import tempfile
import unittest

import yaml

SCRIPTS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, SCRIPTS)

from config_tool import cyclo_config  # noqa: E402
from identify_boards import merge, read_old, write  # noqa: E402

SETS = {'left': ('/dev/l-leader', '/dev/l-follower'), 'right': ('/dev/r-leader', '/dev/r-follower')}


class PortsRewrite(unittest.TestCase):
    """TC-STA-015-01: ./omx ports keeps camera settings and data_dir and moves to top/side."""

    def test_keeps_settings_and_data_dir(self):
        old = {'cameras': {'top': {'device': '/dev/old-top', 'fps': 30, 'controls': {'focus_automatic_continuous': 0}}},
               'data_dir': '/srv/omx-data'}
        data = merge(old, SETS, {'top': '/dev/new-top', 'side': '/dev/new-side'})
        self.assertEqual(data['cameras']['top'], {'device': '/dev/new-top', 'fps': 30,
                                                  'controls': {'focus_automatic_continuous': 0}})
        self.assertEqual(data['cameras']['side'], {'device': '/dev/new-side'})
        self.assertEqual(data['data_dir'], '/srv/omx-data')
        self.assertEqual(data['sets']['right'], {'leader_port': '/dev/r-leader', 'follower_port': '/dev/r-follower'})

    def test_old_numbered_cameras_are_replaced(self):
        data = merge({'cameras': {'camera1': '/dev/a', 'camera2': '/dev/b'}}, SETS, {'top': '/dev/a', 'side': '/dev/b'})
        self.assertEqual(list(data['cameras']), ['top', 'side'])

    def test_no_cameras(self):
        self.assertNotIn('cameras', merge({}, SETS, {}))

    def test_skipped_roles_keep_old_entries(self):
        old = {'cameras': {'top': {'device': '/dev/t', 'controls': {'exposure_auto': 1}}, 'side': '/dev/s'}}
        self.assertEqual(merge(old, SETS, {})['cameras'],
                         {'top': {'device': '/dev/t', 'controls': {'exposure_auto': 1}}, 'side': {'device': '/dev/s'}})
        self.assertEqual(merge(old, SETS, {'side': '/dev/s2'})['cameras']['side'], {'device': '/dev/s2'})

    def test_unreadable_old_file_starts_fresh(self):
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, 'sets.yaml')
            with open(path, 'w', encoding='utf-8') as f:
                f.write('sets: [unclosed\n')
            self.assertEqual(read_old(path), {})
            write(path, SETS, {'top': '/dev/t'})
            with open(path, encoding='utf-8') as f:
                self.assertEqual(yaml.safe_load(f)['cameras'], {'top': {'device': '/dev/t'}})

    def test_write_reads_back(self):
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, 'sets.yaml')
            with open(path, 'w', encoding='utf-8') as f:
                yaml.safe_dump({'data_dir': '/srv/omx-data'}, f)
            write(path, SETS, {'top': '/dev/t'})
            with open(path, encoding='utf-8') as f:
                data = yaml.safe_load(f)
        self.assertEqual(data['data_dir'], '/srv/omx-data')
        self.assertEqual(data['cameras'], {'top': {'device': '/dev/t'}})


class CamerasCommand(unittest.TestCase):
    """config_tool cameras reads both the old string form and the new device form."""

    def cameras(self, content):
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, 'sets.yaml')
            with open(path, 'w', encoding='utf-8') as f:
                f.write(content)
            out = subprocess.run([sys.executable, os.path.join(SCRIPTS, 'config_tool.py'), '--file', path, 'cameras'],
                                 capture_output=True, text=True, check=True).stdout
        return out.split('\n')[:-1]

    def test_both_forms(self):
        content = ('sets:\n  left: {leader_port: a, follower_port: b}\n'
                   'cameras:\n  top: {device: /dev/t, fps: 30}\n  side: /dev/s\n  spare: {fps: 30}\n')
        self.assertEqual(self.cameras(content), ['top /dev/t', 'side /dev/s'])

    def test_cyclo_images_default_to_top_and_side(self):
        images = cyclo_config('left', {})['orchestrator']['ros__parameters']['omx_left']['observation']['images']
        self.assertEqual(list(images), ['top', 'side'])


if __name__ == '__main__':
    unittest.main()
