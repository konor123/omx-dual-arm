import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
for path in (os.path.join(HERE, '..'), os.path.join(HERE, '..', '..', 'omx_collision_guard')):
    if path not in sys.path:
        sys.path.insert(0, os.path.abspath(path))
