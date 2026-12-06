import os
import tempfile
import unittest

from omx_floor_guard.config import load


def write(text):
    f = tempfile.NamedTemporaryFile('w', suffix='.yaml', delete=False)
    f.write(text)
    f.close()
    return f.name


class ConfigTest(unittest.TestCase):

    def test_defaults_without_a_file(self):
        """TC-STA-020-01: no file gives floor 0 and 3 mm for every set."""
        self.assertEqual(load('/nonexistent/floor.yaml', ['left', 'right']),
                         {'left': (0.0, 0.003), 'right': (0.0, 0.003)})

    def test_values(self):
        path = write('margin: 5\nsets:\n  left:\n    floor: -4\n')
        try:
            limits = load(path, ['left', 'right'])
        finally:
            os.unlink(path)
        self.assertAlmostEqual(limits['left'][0], -0.004)
        self.assertAlmostEqual(limits['left'][1], 0.005)
        self.assertEqual(limits['right'], (0.0, 0.005))

    def test_bad_values(self):
        """TC-STA-020-01: values that are not numbers, out of range or unknown keys are refused."""
        for text in ('margin: -1\n', 'margin: .nan\n', 'margin: true\n', 'height: 3\n',
                     'sets:\n  left:\n    floor: 500\n', 'sets:\n  left:\n    base: 0\n', 'sets: [1]\n'):
            path = write(text)
            try:
                with self.assertRaises(ValueError, msg=text):
                    load(path, ['left'])
            finally:
                os.unlink(path)


if __name__ == '__main__':
    unittest.main()
