"""MuJoCo simulation of the four-arm OMX towel setup (two followers, two leader shadows).

See sim/README.md. The followers use the joint frames of omx_collision_guard.model
(the upstream omx_f URDF), the work-table coordinates of configs/guard.yaml and
PLAN.md 3.5, and the 12-joint naming of scripts/dual_arm.py.
"""
import os
import sys

REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
for _path in (os.path.join(REPO, 'omx_collision_guard'), os.path.join(REPO, 'scripts')):
    if _path not in sys.path:
        sys.path.insert(0, _path)
