"""Build the MuJoCo model of the work table (PLAN.md 3.5).

World frame = work-table frame of PLAN.md 3.5 in metres: origin between the two
follower joint-1 axes on the table top, x to the operator's right, y away from
the operator, z up.

* Followers ``left`` and ``right``: bases and yaw from configs/guard.yaml (or the
  example file). Joint frames and axes are those of omx_collision_guard.model,
  i.e. the upstream omx_f URDF; masses and inertias are the URDF values.
  Collision shapes are boxes around each mesh, the two fingertips are pads
  measured from the finger meshes.
* Leaders: kinematic shadows (no collision, gravity compensated) at the leader
  bases of PLAN.md 3.5. They draw the operator input; the real OMX-L has other
  link lengths, only the joint values matter (the follower copies them).
* Mat, towel (MuJoCo flex grid), and the cameras of sim/cameras.yaml (two top views).

Meshes are optional: if the upstream mesh folder is found (OMX_MESH_DIR,
sim/assets/omx_f, ~/open_manipulator/...), they are drawn; otherwise the
collision boxes are drawn instead. Physics is the same either way.
"""
from __future__ import annotations

import math
import os
from dataclasses import dataclass, field

import numpy as np

from . import REPO
from omx_collision_guard.layout import load as load_guard  # noqa: E402
from omx_collision_guard.model import _FRAMES  # noqa: E402
from dual_arm import ARMS, JOINTS  # noqa: E402

MESH_FILES = ('follower_01_base', 'follower_02_base_tilt_Revised', 'follower_03_middle_verticle',
              'follower_04_middle_horizontal', 'follower_05_tip', 'follower_06_pan_Revised',
              'follower_07_gripper_motorized', 'follower_08_gripper_gear')

# URDF inertials: mass, centre of mass, (ixx, iyy, izz, ixy, ixz, iyz)
INERTIA = (
    (0.22389051, (-0.014412508, -0.003149888, 0.019276599), (3.5680461e-04, 2.1941932e-04, 4.5575899e-04, -3.2971789e-06, 1.9076767e-05, 1.4071642e-06)),
    (0.065987041, (-6.2236205e-06, 6.049232e-04, 0.047418803), (2.1731667e-05, 2.1351513e-05, 1.1657955e-05, -7.6702212e-09, 6.6046977e-09, -3.7906717e-07)),
    (0.087221471, (0.018089916, 2.977876e-04, 0.099005452), (1.0307915e-04, 1.2086327e-04, 4.1993677e-05, -9.2378697e-07, -2.2596578e-05, -1.9374145e-06)),
    (0.083759129, (0.087398602, 4.131007e-04, -0.003582921), (1.5203101e-05, 2.2606158e-04, 2.3066887e-04, -5.8569583e-07, -8.2013982e-06, 4.169928e-07)),
    (0.029975063, (0.02323498, 6.773538e-05, 0.005976131), (5.099513e-06, 7.0990471e-06, 6.3119495e-06, 2.6331668e-08, -7.7603197e-07, 1.6379679e-09)),
    (0.043810887, (0.028072407, 2.413594e-05, 0.013528914), (2.3694459e-05, 2.3236924e-05, 7.1806291e-06, -2.6142526e-08, -2.9392841e-06, 7.5430405e-08)),
    (0.012090677, (0.016164565, 0.001273103, 2.729160e-04), (2.7083287e-06, 6.8733728e-06, 4.6941881e-06, 1.3972453e-07, 5.8887943e-08, 1.5370708e-08)),
    (0.012090677, (0.016164565, -0.001273103, 2.729160e-04), (2.7083287e-06, 6.8733728e-06, 4.6941881e-06, -1.3972453e-07, 5.8887943e-08, -1.5370708e-08)),
)

# Collision boxes (centre, half size) per link frame, from the mesh bounds.
BOXES = {
    0: [((0.0, 0.0, 0.0288), (0.06, 0.075, 0.0288))],
    1: [((0.0, 0.0005, 0.045), (0.0198, 0.0205, 0.0297))],
    2: [((0.0213, 0.0, 0.0594), (0.0315, 0.0268, 0.0691))],
    3: [((0.0809, 0.0, -0.0062), (0.0906, 0.0268, 0.0164))],
    4: [((0.0176, 0.0, 0.0075), (0.0256, 0.0225, 0.017))],
    5: [((0.0315, 0.0, 0.0258), (0.0226, 0.017, 0.0408))],
}
# Finger pads in the link6 frame; link7 is the mirror image in y.
FINGER = [((0.022, 0.004, 0.0), (0.022, 0.0058, 0.016)),      # root
          ((0.0555, -0.0031, 0.0), (0.0105, 0.006, 0.010))]   # tip pad (what pinches)
# Rounded version (capsules: end a, end b, radius); box corners pierce the cloth triangles.
FINGER_CAPSULES = [((0.004, 0.004, 0.0), (0.040, 0.004, 0.0), 0.0058),
                   ((0.044, -0.0031, 0.005), (0.060, -0.0031, 0.005), 0.0058),
                   ((0.044, -0.0031, -0.005), (0.060, -0.0031, -0.005), 0.0058)]
TCP = (0.09193, -0.0016, 0.0)   # end_effector_link in link5 (URDF)

# Follower position servo model (Dynamixel in position mode, stall torques of PLAN.md 3.1).
KP = {'joint1': 30.0, 'joint2': 30.0, 'joint3': 30.0, 'joint4': 10.0, 'joint5': 10.0, 'gripper': 8.0}
FORCE = {'joint1': 1.5, 'joint2': 1.5, 'joint3': 1.5, 'joint4': 0.6, 'joint5': 0.6, 'gripper': 0.3}
ARMATURE = {'joint1': 0.008, 'joint2': 0.008, 'joint3': 0.008, 'joint4': 0.002, 'joint5': 0.002, 'gripper': 0.001}

# Joint ranges (rad): configs/dual_arm.example.yaml `limits` (the policy gate limits).
RANGE = {'joint1': (-1.5708, 1.5708), 'joint2': (-1.81, 1.60), 'joint3': (-1.52, 1.62),
         'joint4': (-3.0, 3.0), 'joint5': (-3.0, 3.0), 'gripper_joint_1': (-0.1, 1.1)}

# Start pose of upstream omx_f_follower_ai/initial_positions.yaml (step2).
START_POSE = (0.0, -1.57, 1.57, 1.57, 0.0, 0.0)


def find_mesh_dir() -> str | None:
    """Folder with the upstream OMX-F STL meshes, or None."""
    here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    tail = os.path.join('open_manipulator_description', 'meshes', 'omx_f')
    for d in (os.environ.get('OMX_MESH_DIR', ''),
              os.path.join(here, 'assets', 'omx_f'),
              os.path.join(os.path.expanduser('~'), 'open_manipulator', tail),
              os.path.join(os.path.expanduser('~'), 'open_manipulator', 'open_manipulator', tail)):
        if d and all(os.path.isfile(os.path.join(d, f + '.stl')) for f in MESH_FILES):
            return d
    return None


# dual_arm.CAMERAS: the names the real omx_dual pipeline expects today. The sim takes its
# names from sim/cameras.yaml (now top_left, top_right); sim/cameras_top_side.yaml keeps these.
CAMERA_NAMES = ('top', 'side')
NAME_RE = r'^[a-z][a-z0-9_]*$'


LAYOUT_KEYS = ('guard_file', 'cameras_file', 'towel_width', 'towel_depth', 'towel_near_y', 'towel_mass_g',
               'leader_bases', 'mat_x', 'mat_y')


def layout_file() -> str | None:
    """The sim layout file named by OMX_SIM_LAYOUT (e.g. sim/layouts/real_270.yaml), or None."""
    path = os.environ.get('OMX_SIM_LAYOUT')
    if not path:
        return None
    return path if os.path.isabs(path) else os.path.join(REPO, path)


def layout() -> dict:
    """Work-table values of the OMX_SIM_LAYOUT file ({} without it). Paths are repo-relative.

    Only the simulation reads it; the real arm's configs/guard.yaml is never written.
    """
    path = layout_file()
    if path is None:
        return {}
    import yaml
    with open(path, encoding='utf-8') as f:
        doc = yaml.safe_load(f) or {}
    unknown = set(doc) - set(LAYOUT_KEYS) - {'name'}
    if unknown:
        raise ValueError(f'{path}: unknown keys {sorted(unknown)}')
    for k in ('guard_file', 'cameras_file'):
        if k in doc and not os.path.isabs(doc[k]):
            doc[k] = os.path.join(REPO, doc[k])
    for k in ('leader_bases', 'mat_x', 'mat_y'):
        if k in doc:
            doc[k] = tuple(tuple(float(v) for v in x) if isinstance(x, (list, tuple)) else float(x) for x in doc[k])
    return doc


DEFAULT_LAYOUT_NAME = 'default (configs/guard*.yaml, sim/cameras.yaml, towel 300 x 200 mm)'


def layout_name() -> str:
    return layout().get('name', DEFAULT_LAYOUT_NAME)


def _from_layout(key, default):
    return lambda: layout().get(key, default)


def default_cameras_file() -> str:
    return (os.environ.get('OMX_SIM_CAMERAS') or layout().get('cameras_file')
            or os.path.join(REPO, 'sim', 'cameras.yaml'))


@dataclass
class CameraSpec:
    """One camera from sim/cameras.yaml. Lengths in mm, angles in degrees."""
    pos_mm: tuple
    yaw_deg: float = 0.0
    pitch_deg: float = 0.0
    roll_deg: float = 0.0
    fovy_deg: float = 45.0
    width: int = 320
    height: int = 240

    def axes(self):
        """(right, up) unit vectors of the image in the world frame (MuJoCo xyaxes)."""
        y, p, r = (math.radians(a) for a in (self.yaw_deg, self.pitch_deg, self.roll_deg))
        f = np.array([math.cos(p) * math.cos(y), math.cos(p) * math.sin(y), -math.sin(p)])
        right = np.array([math.sin(y), -math.cos(y), 0.0])
        up = np.cross(right, f)
        # roll clockwise as seen by the camera
        right, up = right * math.cos(r) - up * math.sin(r), up * math.cos(r) + right * math.sin(r)
        return right, up


def load_cameras(path: str | None = None):
    """(fps, {name: CameraSpec}) from the camera file. look_at_mm replaces yaw and pitch."""
    import yaml
    path = path or default_cameras_file()
    with open(path, encoding='utf-8') as f:
        doc = yaml.safe_load(f) or {}
    fps = doc.get('fps')
    if not isinstance(fps, (int, float)) or fps <= 0:
        raise ValueError(f'{path}: fps must be a positive number')
    import re
    entries = doc.get('cameras') or {}
    if not isinstance(entries, dict) or not entries:
        raise ValueError(f'{path}: cameras needs at least one camera')
    cams = {}
    for name, e in entries.items():   # file order = image order in the dataset and the policy
        if not isinstance(name, str) or not re.match(NAME_RE, name):
            raise ValueError(f'{path}: camera name {name!r}: lower-case letters, digits and _ only')
        e = dict(e or {})
        if 'pos_mm' not in e:
            raise ValueError(f'{path}: cameras.{name}.pos_mm is missing')
        pos = np.array(e['pos_mm'], float)
        if 'look_at_mm' in e:
            d = np.array(e.pop('look_at_mm'), float) - pos
            e['yaw_deg'] = math.degrees(math.atan2(d[1], d[0])) if np.hypot(d[0], d[1]) > 1e-9 else e.get('yaw_deg', 90.0)
            e['pitch_deg'] = math.degrees(math.atan2(-d[2], math.hypot(d[0], d[1])))
        unknown = set(e) - {'pos_mm', 'yaw_deg', 'pitch_deg', 'roll_deg', 'fovy_deg', 'width', 'height'}
        if unknown:
            raise ValueError(f'{path}: cameras.{name}: unknown keys {sorted(unknown)}')
        e['pos_mm'] = tuple(float(v) for v in pos)
        spec = CameraSpec(**e)
        if spec.width <= 0 or spec.height <= 0 or not 0 < spec.fovy_deg < 180:
            raise ValueError(f'{path}: cameras.{name}: width, height and fovy_deg must be positive')
        cams[name] = spec
    return int(fps) if float(fps).is_integer() else float(fps), cams


def default_guard_file() -> str:
    if layout().get('guard_file'):
        return layout()['guard_file']
    real = os.path.join(REPO, 'configs', 'guard.yaml')
    return real if os.path.isfile(real) else os.path.join(REPO, 'configs', 'guard.example.yaml')


@dataclass
class SceneConfig:
    """Work-table values. Lengths in mm like PLAN.md and TODOs.md ('현장에서 정할 값').

    The defaults are the 300 mm layout of the 12-05/12-06 runs; OMX_SIM_LAYOUT replaces
    the LAYOUT_KEYS values (sim/layouts/real_270.yaml: the PLAN.md 3.5 layout).
    """
    guard_file: str = field(default_factory=default_guard_file)
    towel_width: float = field(default_factory=_from_layout('towel_width', 300.0))      # X
    towel_depth: float = field(default_factory=_from_layout('towel_depth', 200.0))      # Y
    towel_near_y: float = field(default_factory=_from_layout('towel_near_y', 150.0))    # near edge
    towel_mass_g: float = field(default_factory=_from_layout('towel_mass_g', 24.0))     # 400 g/m^2 (PLAN.md 3.2)
    cloth_spacing: float = 12.5         # mm between flex vertices along X (Y: depth split evenly, towel_spacing_y)
    cloth_radius: float = 2.0           # mm, half the simulated thickness (4 mm)
    cloth_selfcollide: str = 'auto'     # 'none' is faster but the folded layer sinks through the lower one
    leader_bases: tuple = field(default_factory=_from_layout('leader_bases', ((-200.0, -500.0, 0.0), (200.0, -500.0, 0.0))))
    cameras_file: str = field(default_factory=default_cameras_file)   # sim/cameras.yaml
    mat_x: tuple = field(default_factory=_from_layout('mat_x', (-250.0, 250.0)))
    mat_y: tuple = field(default_factory=_from_layout('mat_y', (80.0, 450.0)))
    mat_thickness: float = 5.0
    timestep: float = 0.002
    finger_friction: float = 1.5
    impratio: float = 10.0
    cloth_young: float = 3e4           # Pa, bending stiffness of the flex shell; 0 = no bending stiffness
    pad_condim: int = 4
    pad_shape: str = 'capsule'          # 'capsule' or 'box'
    towel_friction: float = 0.8
    mesh_dir: str | None = field(default_factory=find_mesh_dir)
    leaders: bool = True

    def __post_init__(self):
        self.fps, self.cameras = load_cameras(self.cameras_file)

    @property
    def towel_corners(self):
        """(x, y) in metres of the flat towel: near-left, near-right, far-left, far-right."""
        w, d, y0 = self.towel_width / 1000, self.towel_depth / 1000, self.towel_near_y / 1000
        return np.array([[-w / 2, y0], [w / 2, y0], [-w / 2, y0 + d], [w / 2, y0 + d]])

    def grid(self):
        nx = int(round(self.towel_width / self.cloth_spacing)) + 1
        ny = int(round(self.towel_depth / self.cloth_spacing)) + 1
        return nx, ny

    @property
    def towel_spacing_x(self) -> float:
        """mm between vertices along X, so the grid spans exactly towel_width."""
        return self.towel_width / (self.grid()[0] - 1)

    @property
    def towel_spacing_y(self) -> float:
        """mm between vertices along Y (215 mm: 17 cells of 12.65 mm; 200 mm: 12.5 mm as before)."""
        return self.towel_depth / (self.grid()[1] - 1)


def _v(x):
    return ' '.join(f'{float(v):.6g}' for v in x)


def _quat_from_matrix(r):
    q = np.empty(4)
    t = np.trace(r)
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        q[:] = 0.25 * s, (r[2, 1] - r[1, 2]) / s, (r[0, 2] - r[2, 0]) / s, (r[1, 0] - r[0, 1]) / s
    else:
        i = int(np.argmax(np.diag(r)))
        j, k = (i + 1) % 3, (i + 2) % 3
        s = math.sqrt(1.0 + r[i, i] - r[j, j] - r[k, k]) * 2
        q[0] = (r[k, j] - r[j, k]) / s
        q[1 + i] = 0.25 * s
        q[1 + j] = (r[j, i] + r[i, j]) / s
        q[1 + k] = (r[k, i] + r[i, k]) / s
    return q / np.linalg.norm(q)


def joint_short(j):
    return 'gripper' if j.startswith('gripper') else j


class _Builder:

    def __init__(self, cfg: SceneConfig):
        self.cfg = cfg
        self.meshes = cfg.mesh_dir is not None
        self.out = []

    def arm(self, prefix, base_t, leader):
        """Body tree of one arm. prefix: 'left' or 'leader_left'."""
        cls = 'leader' if leader else 'follower'
        pos, quat = base_t[:3, 3], _quat_from_matrix(base_t[:3, :3])
        lines = [f'<body name="{prefix}/link0" pos="{_v(pos)}" quat="{_v(quat)}" childclass="{cls}">']
        lines += self.link_geoms(prefix, 0, leader)
        # Frames 1..7 of omx_collision_guard.model; 6 and 7 hang from link5.
        depth = 1
        open_bodies = []
        for index, (parent, origin, axis, joint, sign) in enumerate(_FRAMES[:7], start=1):
            name = JOINTS[joint] if index <= 6 else 'gripper_joint_2'
            if index == 7:
                lines.append('  ' * depth + '</body>')   # close link6
                depth -= 1
            ax = _v(axis) if sign > 0 else _v(-np.asarray(axis))
            ind = '  ' * depth
            lines.append(f'{ind}<body name="{prefix}/link{index}" pos="{_v(origin)}"'
                         + ('' if not leader else ' gravcomp="1"') + '>')
            m, c, i = INERTIA[index]
            lines.append(f'{ind}  <inertial pos="{_v(c)}" mass="{m}" fullinertia="{_v(i)}"/>')
            short = joint_short(name)
            lo, hi = RANGE['gripper_joint_1' if short == 'gripper' else name]
            lines.append(f'{ind}  <joint name="{prefix}/{name}" axis="{ax}" range="{lo} {hi}" '
                         f'armature="{ARMATURE[short]}" damping="{0.5 if leader else 0.05}"/>')
            lines += [ind + '  ' + g for g in self.link_geoms(prefix, index, leader)]
            if index == 5:
                lines.append(f'{ind}  <site name="{prefix}/tcp" pos="{_v(TCP)}" size="0.004" rgba="1 0 0 1" group="4"/>')
            depth += 1
            open_bodies.append(index)
        while depth > 0:
            depth -= 1
            lines.append('  ' * depth + '</body>')
        self.out += lines

    def link_geoms(self, prefix, index, leader):
        out = []
        show_boxes = not self.meshes
        if self.meshes:
            rgba = '0.55 0.75 1 0.35' if leader else '0.22 0.22 0.24 1'
            group = ' group="1"' if leader else ''
            out.append(f'<geom type="mesh" mesh="m{index}" class="visual" rgba="{rgba}"{group}/>')
        boxes = BOXES.get(index)
        if index in (6, 7):
            mirror = 1.0 if index == 6 else -1.0
            if self.cfg.pad_shape == 'capsule':
                group = '' if show_boxes else ' group="3"'
                for k, (a, b, r) in enumerate(FINGER_CAPSULES):
                    if leader:
                        continue
                    name = f' name="{prefix}/pad{index}"' if k == 1 else ''
                    fa, fb = (a[0], mirror * a[1], a[2]), (b[0], mirror * b[1], b[2])
                    out.append(f'<geom{name} type="capsule" fromto="{_v(fa)} {_v(fb)}" size="{r}" class="pad"{group}/>')
                return out
            boxes = [((c[0], mirror * c[1], c[2]), h) for c, h in FINGER]
        for k, (c, h) in enumerate(boxes):
            if leader:
                if show_boxes:
                    out.append(f'<geom type="box" pos="{_v(c)}" size="{_v(h)}" class="visual" group="1" rgba="0.55 0.75 1 0.35"/>')
                continue
            name = f' name="{prefix}/pad{index}"' if index in (6, 7) and k == 1 else ''
            cls = 'pad' if index in (6, 7) else 'collision'
            group = '' if show_boxes else ' group="3"'
            rgba = ' rgba="0.25 0.25 0.28 1"' if show_boxes else ''
            out.append(f'<geom{name} type="box" pos="{_v(c)}" size="{_v(h)}" class="{cls}"{group}{rgba}/>')
        return out

    def build(self):
        cfg = self.cfg
        layout = load_guard(cfg.guard_file, list(ARMS))
        mm = 0.001
        nx, ny = cfg.grid()
        mat_top = cfg.mat_thickness * mm
        towel_c = (0.0, (cfg.towel_near_y + cfg.towel_depth / 2) * mm, mat_top + cfg.cloth_radius * mm + 0.0005)
        sp = cfg.cloth_spacing * mm
        o = self.out
        o.append('<mujoco model="omx_four_arm_towel">')
        o.append('<compiler angle="radian" autolimits="true"/>')
        o.append(f'<option timestep="{cfg.timestep}" integrator="Euler" cone="elliptic" impratio="{cfg.impratio}"/>')
        o.append(f'<visual><global offwidth="{max([1280] + [c.width for c in cfg.cameras.values()])}" '
                 f'offheight="{max([960] + [c.height for c in cfg.cameras.values()])}"/>'
                 '<quality shadowsize="2048"/><headlight ambient="0.45 0.45 0.45" diffuse="0.5 0.5 0.5"/></visual>')
        o.append('<default>'
                 '<default class="follower"><geom contype="1" conaffinity="1" condim="3" friction="0.6 0.005 0.0001"/></default>'
                 '<default class="leader"><geom contype="0" conaffinity="0" density="0" group="2"/></default>'
                 '<default class="visual"><geom contype="0" conaffinity="0" group="2" density="0"/></default>'
                 '<default class="collision"><geom group="3" density="0"/></default>'
                 f'<default class="pad"><geom density="0" condim="{cfg.pad_condim}" friction="{cfg.finger_friction} 0.01 0.0002" '
                 'solref="0.004 1" solimp="0.95 0.99 0.001" rgba="0.9 0.2 0.2 1"/></default>'
                 '</default>')
        o.append('<asset>')
        o.append('<texture name="grid" type="2d" builtin="checker" rgb1="0.82 0.80 0.76" rgb2="0.78 0.76 0.72" width="512" height="512"/>')
        o.append('<material name="table" texture="grid" texrepeat="8 8"/>')
        if self.meshes:
            for k, f in enumerate(MESH_FILES):
                o.append(f'<mesh name="m{k}" file="{os.path.join(cfg.mesh_dir, f + ".stl")}" scale="0.001 0.001 0.001"/>')
        o.append('</asset>')
        o.append('<worldbody>')
        o.append('<light pos="0 0.25 1.5" dir="0 0 -1" diffuse="0.6 0.6 0.6" castshadow="false"/>')
        o.append('<geom name="table" type="plane" size="0.8 1.0 0.01" pos="0 -0.2 0" material="table" contype="1" conaffinity="1"/>')
        mx, my = (np.array(cfg.mat_x) * mm), (np.array(cfg.mat_y) * mm)
        o.append(f'<geom name="mat" type="box" pos="{_v(((mx[0] + mx[1]) / 2, (my[0] + my[1]) / 2, mat_top / 2))}" '
                 f'size="{_v(((mx[1] - mx[0]) / 2, (my[1] - my[0]) / 2, mat_top / 2))}" rgba="0.15 0.32 0.22 1" '
                 f'friction="{cfg.towel_friction} 0.005 0.0001" contype="1" conaffinity="1"/>')
        # Corner marks of the flat towel (drawn on the mat, no collision).
        for x, y in cfg.towel_corners:
            o.append(f'<site pos="{_v((x, y, mat_top))}" size="0.004 0.0003" type="cylinder" rgba="1 1 1 1"/>')
        for name, cam in cfg.cameras.items():
            right, up = cam.axes()
            o.append(f'<camera name="{name}" pos="{_v(np.array(cam.pos_mm) * mm)}" '
                     f'xyaxes="{_v(np.round(right, 9))} {_v(np.round(up, 9))}" fovy="{cam.fovy_deg:.6g}"/>')
        o.append('<camera name="operator" pos="0 -0.85 0.55" xyaxes="1 0 0 0 0.5 0.866" fovy="55"/>')
        for arm in ARMS:
            self.arm(arm, layout.arms[arm].base_t, leader=False)
        if cfg.leaders:
            from omx_collision_guard.model import base_transform
            for arm, base in zip(ARMS, cfg.leader_bases):
                self.arm(f'leader_{arm}', base_transform(np.array(base) * mm, 90.0), leader=True)
        sx, sy = cfg.towel_spacing_x * mm, cfg.towel_spacing_y * mm    # equal to sp for 300 x 200 mm
        o.append(f'<flexcomp name="towel" type="grid" dim="2" count="{nx} {ny} 1" spacing="{sx} {sy} {sp}" '
                 f'pos="{_v(towel_c)}" radius="{cfg.cloth_radius * mm}" mass="{cfg.towel_mass_g / 1000}" '
                 'rgba="0.98 0.80 0.15 1">'
                 f'<contact condim="4" friction="{cfg.towel_friction} 0.005 0.0001" solref="0.004 1" '
                 f'solimp="0.95 0.99 0.0005" selfcollide="{cfg.cloth_selfcollide}"/>'
                 '<edge equality="true" damping="0.002"/>'
                 + (f'<elasticity young="{cfg.cloth_young}" poisson="0.2" thickness="0.002" damping="0.0002" '
                    'elastic2d="bend"/>' if cfg.cloth_young > 0 else '')
                 + '</flexcomp>')
        o.append('</worldbody>')
        # Fingers of one gripper do not collide with each other (they meet when closed).
        o.append('<contact>')
        for arm in ARMS:
            o.append(f'<exclude body1="{arm}/link6" body2="{arm}/link7"/>')
            # link0 is welded to the world, so MuJoCo's parent filter does not cover it.
            o.append(f'<exclude body1="{arm}/link0" body2="{arm}/link1"/>')
            # The link2 box is wider than the rounded part near the joint-2 axis.
            o.append(f'<exclude body1="{arm}/link0" body2="{arm}/link2"/>')
        o.append('</contact>')
        o.append('<actuator>')
        for prefix in list(ARMS) + ([f'leader_{a}' for a in ARMS] if cfg.leaders else []):
            leader = prefix.startswith('leader')
            for j in JOINTS[:5]:
                kp = 5.0 if leader else KP[j]
                fr = '' if leader else f' forcerange="{-FORCE[j]} {FORCE[j]}"'
                lo, hi = RANGE[j]
                o.append(f'<position name="{prefix}/{j}" joint="{prefix}/{j}" kp="{kp}" dampratio="1" '
                         f'ctrlrange="{lo} {hi}"{fr}/>')
            lo, hi = RANGE['gripper_joint_1']
            kp = 2.0 if leader else KP['gripper']
            fr = '' if leader else f' forcerange="{-FORCE["gripper"]} {FORCE["gripper"]}"'
            o.append(f'<position name="{prefix}/gripper_joint_1" joint="{prefix}/gripper_joint_1" kp="{kp}" '
                     f'dampratio="1" ctrlrange="{lo} {hi}"{fr}/>')
            # The second finger mimics gripper_joint_1 x -1 (URDF): its axis is flipped, so it takes the same value.
            o.append(f'<position name="{prefix}/gripper_joint_2" joint="{prefix}/gripper_joint_2" kp="{kp}" '
                     f'dampratio="1" ctrlrange="{lo} {hi}"{fr}/>')
        o.append('</actuator>')
        o.append('</mujoco>')
        return '\n'.join(o)


def build_xml(cfg: SceneConfig | None = None) -> str:
    return _Builder(cfg or SceneConfig()).build()


def build_model(cfg: SceneConfig | None = None):
    import mujoco
    return mujoco.MjModel.from_xml_string(build_xml(cfg))
