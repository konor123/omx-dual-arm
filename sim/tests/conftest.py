import os
import sys

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import omx_sim  # noqa: E402,F401  (adds omx_collision_guard and scripts to sys.path)
