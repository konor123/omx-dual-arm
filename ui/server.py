#!/usr/bin/env python3
"""OMX panel: a browser front for ./omx, the live ROS view and the learning tools.

Runs on the PC the arms are connected to, with the Python standard library and PyYAML.

    ./omx panel                  # http://127.0.0.1:7095
    OMX_PANEL_HOST=0.0.0.0 ./omx panel

Robot commands go through ./omx exactly as in a terminal; the confirmations the
terminal asks are asked in the browser and passed on as -y. Live values and
camera images come from scripts/ui_bridge.py, which this server starts in the
robot container while Zenoh is up. Learning jobs run learning/*.py in a
container of the Cyclo LeRobot worker image.
"""
from __future__ import annotations

import json
import os
import platform
import re
import shlex
import signal
import subprocess
import sys
import threading
import time
import urllib.error
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import yaml

UI = Path(__file__).resolve().parent
REPO = UI.parent
sys.path.insert(0, str(REPO / 'learning'))
import omx_lerobot  # noqa: E402

OMX = REPO / 'omx'
STATIC = UI / 'static'
HOME = Path.home()
ROBOT = os.environ.get('OMX_ROBOT_CONTAINER', 'open_manipulator')
CYCLO = os.environ.get('OMX_CYCLO_CONTAINER', 'cyclo_intelligence')
CYCLO_DIR = Path(os.environ.get('OMX_CYCLO_DIR', HOME / 'cyclo_intelligence'))
WORKSPACE = CYCLO_DIR / 'docker' / 'workspace'
CYCLO_URL = f'http://localhost:{os.environ.get("CYCLO_UI_PORT", "7080")}'
MOCK = os.environ.get('OMX_MOCK', '0') == '1'
HOST = os.environ.get('OMX_PANEL_HOST', '127.0.0.1')
PORT = int(os.environ.get('OMX_PANEL_PORT', '7095'))
BRIDGE_PORT = int(os.environ.get('OMX_PANEL_BRIDGE_PORT', '7091'))
BRIDGE_URL = f'http://127.0.0.1:{BRIDGE_PORT}'
RUN = '/tmp/omx'
BRIDGE_IN = f'{RUN}/ui_bridge.py'
ARCH = 'arm64' if platform.machine() in ('aarch64', 'arm64') else 'amd64'
LEARN_IMAGE = os.environ.get('OMX_LEARN_IMAGE', f'robotis/lerobot-zenoh:1.4.2-{ARCH}')
LEARN_CONTAINER = os.environ.get('OMX_LEARN_CONTAINER', 'omx_learn')
LEROBOT_SERVER = 'lerobot_server'
JOBS_DIR = WORKSPACE / 'omx_ui' / 'jobs'
REPO_IN = '/opt/omx-dual-arm'
LOG_FREQ = 200          # learning/omx_lerobot.train_command logs every 200 steps
KEEP_LINES = 4000
ANSI = re.compile(r'\x1b\[[0-9;?]*[A-Za-z]')
NAME = re.compile(r'^[A-Za-z0-9][A-Za-z0-9_.-]{0,79}$')


def run(cmd, timeout=10, stdin=None):
    """(exit code, stdout) of a short command; 127 when it cannot run."""
    try:
        p = subprocess.run(cmd, input=stdin, capture_output=True, text=True, timeout=timeout)
        return p.returncode, p.stdout
    except (OSError, subprocess.TimeoutExpired):
        return 127, ''


# ---------------------------------------------------------------- configuration

def read_yaml(path):
    try:
        with open(path, encoding='utf-8') as f:
            return yaml.safe_load(f) or {}
    except (OSError, yaml.YAMLError):
        return None


def panel_config():
    sets_file = REPO / 'configs' / 'sets.yaml'
    data = read_yaml(sets_file)
    sets = sorted((data or {}).get('sets') or {}) if isinstance(data, dict) else []
    cameras = list(((data or {}).get('cameras') or {}).keys()) if isinstance(data, dict) else []
    poses = read_yaml(REPO / 'configs' / 'poses.yaml')
    pose_names = sorted((poses.get('poses') or poses).keys()) if isinstance(poses, dict) else []
    return {
        'sets': sets, 'cameras': cameras, 'poses': [p for p in pose_names if NAME.match(str(p))],
        'sets_file': sets_file.exists(), 'guard_file': (REPO / 'configs' / 'guard.yaml').exists(),
        'dual_file': (REPO / 'configs' / 'dual_arm.yaml').exists(),
        'mock': MOCK, 'cyclo_url': CYCLO_URL,
    }


# ---------------------------------------------------------------- status

STATUS_SCRIPT = r'''
c() { ps -eo comm --no-headers | grep -c -E "$1"; }
alive() { [ -f "$1" ] && tr '\0' ' ' < /proc/$(cat "$1")/cmdline 2>/dev/null | grep -q -E "$2" && echo 1 || echo 0; }
has() { pgrep -f "$1" >/dev/null 2>&1 && echo 1 || echo 0; }
echo "zenoh=$(c '^rmw_zenohd')"
echo "zenoh_pid=$(pgrep -x rmw_zenohd | head -n 1)"
echo "control=$(c '^ros2_control_no')"
echo "cameras=$(c '^usb_cam_node_ex')"
echo "monitor=$(alive RUN/monitor.pid dxl_monitor)"
echo "relay=$(has 'scripts/dual_relay[.]py')"
echo "guard=$(has 'omx_collision_guard[.]node')"
echo "pose=$(has 'scripts/pose[.]py')"
echo "port_reader=$(has 'scripts/(joints|identify_boards)[.]py')"
echo "boards=$(ls /dev/serial/by-id/ 2>/dev/null | grep -c OpenRB-150)"
echo "bridge=$(alive RUN/ui_bridge.pid ui_bridge)"
echo "bridge_key=$(cat RUN/ui_bridge.key 2>/dev/null)"
sed 's/^/env_/' RUN/start.env 2>/dev/null
'''.replace('RUN', RUN)


def parse_kv(text):
    out = {}
    for line in text.splitlines():
        if '=' in line:
            k, v = line.split('=', 1)
            out[k.strip()] = v.strip()
    return out


def containers():
    rc, out = run(['docker', 'ps', '-a', '--format', '{{.Names}}\t{{.State}}'], timeout=5)
    if rc != 0:
        return None
    return dict(line.split('\t', 1) for line in out.splitlines() if '\t' in line)


def http_ok(url, timeout=1.0):
    try:
        with urllib.request.urlopen(url, timeout=timeout) as r:
            return 200 <= r.status < 500
    except (urllib.error.URLError, OSError, ValueError):
        return False


def robot_status():
    ctr = containers()
    st = {'docker': ctr is not None, 'robot_container': bool(ctr and ctr.get(ROBOT) == 'running'),
          'cyclo_container': bool(ctr and ctr.get(CYCLO) == 'running'),
          'lerobot_server': bool(ctr and ctr.get(LEROBOT_SERVER) == 'running'),
          'learn_container': (ctr or {}).get(LEARN_CONTAINER)}
    raw = {}
    if st['robot_container']:
        rc, out = run(['docker', 'exec', '-i', ROBOT, 'sh', '-s'], timeout=8, stdin=STATUS_SCRIPT)
        if rc == 0:
            raw = parse_kv(out)
    num = lambda k: int(raw.get(k) or 0)  # noqa: E731
    st.update({
        'zenoh': num('zenoh') > 0, 'zenoh_pid': raw.get('zenoh_pid', ''),
        'control': num('control'), 'cameras': num('cameras'), 'monitor': num('monitor') > 0,
        'relay': num('relay') > 0, 'guard': num('guard') > 0, 'pose': num('pose') > 0,
        'port_reader': num('port_reader') > 0, 'boards': num('boards'),
        'bridge': num('bridge') > 0, 'bridge_key': raw.get('bridge_key', ''),
        'start_env': {k[4:]: v for k, v in raw.items() if k.startswith('env_')},
    })
    st['arms_up'] = st['control'] > 0
    gate = 0
    if st['cyclo_container']:
        rc, out = run(['docker', 'exec', CYCLO, 'sh', '-c',
                       f'[ -f {RUN}/policy_gate.pid ] && kill -0 $(cat {RUN}/policy_gate.pid) 2>/dev/null && echo 1 || echo 0'],
                      timeout=5)
        gate = rc == 0 and out.strip() == '1'
    st['gate'] = bool(gate)
    st['cyclo_ui'] = st['cyclo_container'] and http_ok(CYCLO_URL)
    return st


class StatusCache:
    def __init__(self, ttl=1.5):
        self.ttl, self.lock, self.value, self.at = ttl, threading.Lock(), None, 0.0

    def get(self, fresh=False):
        with self.lock:
            if fresh or self.value is None or time.monotonic() - self.at > self.ttl:
                self.value, self.at = robot_status(), time.monotonic()
            return dict(self.value, age=round(time.monotonic() - self.at, 2))


STATUS = StatusCache()


# ---------------------------------------------------------------- ROS bridge

class Bridge:
    """Keeps scripts/ui_bridge.py running in the robot container while Zenoh is up."""

    def __init__(self):
        self.note = ''
        self.lock = threading.Lock()

    def key(self, st, cfg):
        return f'{st["zenoh_pid"]}|{",".join(cfg["sets"])}|{",".join(cfg["cameras"])}|{BRIDGE_PORT}'

    def stop(self):
        run(['docker', 'exec', ROBOT, 'sh', '-c',
             f'pkill -INT -f "{RUN}/ui_bridge[.]py"; for i in 1 2 3 4 5 6 7 8 9 10; do '
             f'pgrep -f "{RUN}/ui_bridge[.]py" >/dev/null || break; sleep 0.2; done; '
             f'pkill -KILL -f "{RUN}/ui_bridge[.]py"; rm -f {RUN}/ui_bridge.pid {RUN}/ui_bridge.key'],
            timeout=10)

    def start(self, key, cfg):
        run(['docker', 'exec', ROBOT, 'mkdir', '-p', RUN])
        rc, _ = run(['docker', 'cp', str(REPO / 'scripts' / 'ui_bridge.py'), f'{ROBOT}:{BRIDGE_IN}'])
        if rc != 0:
            self.note = '화면 중계 프로그램을 로봇 컨테이너로 복사하지 못했습니다.'
            return
        args = ' '.join(['--port', str(BRIDGE_PORT), '--sets', *map(shlex.quote, cfg['sets']),
                         '--cameras', *map(shlex.quote, cfg['cameras'])])
        script = (f'mkdir -p {RUN}; echo $$ > {RUN}/ui_bridge.pid; echo {shlex.quote(key)} > {RUN}/ui_bridge.key; '
                  f'exec python3 -u {BRIDGE_IN} {args} > {RUN}/ui_bridge.log 2>&1')
        rc, _ = run(['docker', 'exec', '-d', ROBOT, 'bash', '-ic', script])
        self.note = '' if rc == 0 else '화면 중계 프로그램을 시작하지 못했습니다.'

    def tick(self):
        with self.lock:
            st = STATUS.get()
            if not st['robot_container']:
                return
            cfg = panel_config()
            job = JOBS.current
            # ./omx stop ends the bridge before Zenoh; starting it again in between would outlive the stop.
            stopping = bool(job and job.running and job.argv[1:2] == ['stop'])
            if not st['zenoh'] or stopping:
                if st['bridge']:
                    self.stop()
                    STATUS.get(fresh=True)
                return
            want = self.key(st, cfg)
            if st['bridge'] and st['bridge_key'] == want:
                return
            if st['bridge']:
                self.stop()
            self.start(want, cfg)
            STATUS.get(fresh=True)

    def loop(self):
        while True:
            try:
                self.tick()
            except Exception as exc:  # keep supervising; the page shows the note
                self.note = f'화면 중계 감시 오류: {exc}'
            time.sleep(2.0)

    def state(self):
        try:
            with urllib.request.urlopen(f'{BRIDGE_URL}/state', timeout=1.5) as r:
                return json.loads(r.read())
        except (urllib.error.URLError, OSError, ValueError):
            return None


BRIDGE = Bridge()


# ---------------------------------------------------------------- ./omx jobs

class OmxJob:
    def __init__(self, jid, label, argv):
        self.id, self.label, self.argv = jid, label, argv
        self.lines, self.dropped = [], 0
        self.rc = None
        self.started, self.ended = time.time(), None
        env = dict(os.environ)
        env.pop('ASSUME_YES', None)
        self.proc = subprocess.Popen(argv, cwd=REPO, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                                     stderr=subprocess.STDOUT, env=env, start_new_session=True)
        threading.Thread(target=self.read, daemon=True).start()

    def read(self):
        for raw in iter(self.proc.stdout.readline, b''):
            self.add(ANSI.sub('', raw.decode('utf-8', 'replace').rstrip('\n')))
        self.rc = self.proc.wait()
        self.ended = time.time()
        self.add(f'[종료 코드 {self.rc}]')

    def add(self, line):
        self.lines.append(line)
        if len(self.lines) > KEEP_LINES:
            cut = len(self.lines) - KEEP_LINES
            del self.lines[:cut]
            self.dropped += cut

    @property
    def running(self):
        return self.rc is None

    def interrupt(self):
        """Ctrl + C in a terminal: SIGINT to the whole process group."""
        if self.running:
            try:
                os.killpg(self.proc.pid, signal.SIGINT)
            except ProcessLookupError:
                pass

    def view(self, since=0):
        start = max(0, since - self.dropped)
        return {'id': self.id, 'label': self.label, 'argv': self.argv[1:], 'running': self.running,
                'rc': self.rc, 'started': self.started, 'ended': self.ended,
                'next': self.dropped + len(self.lines), 'lines': self.lines[start:]}


class OmxJobs:
    def __init__(self):
        self.lock = threading.Lock()
        self.current = None
        self.count = 0

    def start(self, label, args):
        with self.lock:
            if self.current and self.current.running:
                raise Busy(f'"{self.current.label}"이(가) 아직 실행 중입니다.')
            self.count += 1
            self.current = OmxJob(self.count, label, [str(OMX), *args])
            return self.current

    def stop_then(self, label, args, wait=25.0):
        """Interrupts a running job like Ctrl + C, waits for it, then starts the command."""
        job = self.current
        if job and job.running and job.argv[1:2] == args[:1]:
            return job   # already stopping; a second Ctrl + C would cut ./omx stop short
        if job and job.running:
            job.add('[모두 끄기: 실행 중인 명령에 Ctrl + C를 보냅니다]')
            job.interrupt()
            deadline = time.monotonic() + wait
            while job.running and time.monotonic() < deadline:
                time.sleep(0.2)
            if job.running:
                raise Busy(f'"{job.label}"이(가) {int(wait)}초 안에 끝나지 않았습니다. 다시 누르거나 터미널에서 ./omx stop 을 실행하세요.')
        return self.start(label, args)


class Busy(Exception):
    pass


class BadRequest(Exception):
    pass


JOBS = OmxJobs()


def omx_command(body, cfg, st):
    """(label, args) for a request from the page. Only these commands and options are accepted."""
    cmd = body.get('cmd')
    if cmd == 'start':
        sets = body.get('sets') or []
        if not isinstance(sets, list) or not sets or any(s not in cfg['sets'] for s in sets):
            raise BadRequest('켤 세트를 고르세요.')
        args = ['start', *sorted(set(sets)), '-y']
        for flag in ('no_leader', 'no_ui', 'no_monitor'):
            if body.get(flag):
                args.append('--' + flag.replace('_', '-'))
        if len(set(sets)) > 1:
            args.append('--guard' if body.get('guard') else '--no-guard')
        return '켜기', args
    if cmd == 'pose':
        name = body.get('pose')
        if name not in cfg['poses']:
            raise BadRequest('configs/poses.yaml 에 없는 자세입니다.')
        return f'자세 {name}', ['pose', name, '-y']
    if cmd == 'joints':
        if st['arms_up']:
            raise BadRequest('팔이 켜져 있습니다. 관절 값 읽기는 팔이 꺼져 있을 때만 씁니다.')
        return '관절 값 읽기', ['joints', '--once']
    if cmd == 'cameras':
        return '카메라만 켜기', ['cameras']
    if cmd == 'status':
        return '상태', ['status']
    raise BadRequest(f'모르는 명령: {cmd}')


# ---------------------------------------------------------------- learning

def container_path(path: Path) -> str:
    return '/workspace/' + path.relative_to(WORKSPACE).as_posix()


def host_path(cpath: str) -> Path:
    if not isinstance(cpath, str) or not cpath.startswith('/workspace/') or '..' in cpath.split('/'):
        raise BadRequest(f'작업 폴더 밖의 경로입니다: {cpath}')
    return WORKSPACE / cpath[len('/workspace/'):]


def scan_datasets():
    out = []
    for top in ('lerobot', 'dataset'):
        root = WORKSPACE / top
        if not root.is_dir():
            continue
        for info_path in sorted(root.glob('*/meta/info.json')) + sorted(root.glob('*/*/meta/info.json')):
            ds = info_path.parent.parent
            try:
                info = json.loads(info_path.read_text(encoding='utf-8'))
            except (OSError, ValueError):
                continue
            feats = info.get('features') or {}
            problem = ''
            if info.get('codebase_version') != 'v3.0':
                problem = f'형식 {info.get("codebase_version")} (v3.0 필요)'
            else:
                for key in (omx_lerobot.STATE_KEY, omx_lerobot.ACTION_KEY):
                    try:
                        omx_lerobot.check_feature_names((feats.get(key) or {}).get('names') or [], key)
                    except ValueError as exc:
                        problem = str(exc).splitlines()[0]
                        break
            out.append({
                'name': ds.relative_to(WORKSPACE).as_posix(), 'path': container_path(ds),
                'episodes': info.get('total_episodes'), 'frames': info.get('total_frames'), 'fps': info.get('fps'),
                'cameras': [k.rsplit('.', 1)[-1] for k in feats if k.startswith('observation.images.')],
                'robot': info.get('robot_type'), 'problem': problem, 'mtime': info_path.stat().st_mtime,
            })
    return out


def read_json(path):
    try:
        return json.loads(Path(path).read_text(encoding='utf-8'))
    except (OSError, ValueError):
        return None


def scan_models():
    root = WORKSPACE / 'model' / 'lerobot'
    out = []
    if not root.is_dir():
        return out
    for d in sorted(root.iterdir()):
        if not d.is_dir() or d.name.startswith('.'):
            continue
        cks = []
        ck_root = d / 'checkpoints'
        if ck_root.is_dir():
            for ck in sorted(ck_root.iterdir()):
                pm = ck / 'pretrained_model'
                if (pm / 'config.json').exists():
                    cks.append({'name': ck.name, 'path': container_path(pm)})
        policy, dataset, steps = None, None, None
        cfg = read_json((d / 'checkpoints' / 'last' / 'pretrained_model' / 'train_config.json'))
        if cfg:
            policy = (cfg.get('policy') or {}).get('type')
            dataset = (cfg.get('dataset') or {}).get('root')
            steps = cfg.get('steps')
        exported = None
        if (d / 'config.json').exists():
            c = read_json(d / 'config.json') or {}
            policy = policy or c.get('type')
            exported = container_path(d)
        if not cks and not exported:
            continue
        out.append({'name': d.name, 'policy': policy, 'dataset': dataset, 'steps': steps,
                    'checkpoints': cks, 'exported': exported, 'mtime': d.stat().st_mtime})
    return out


def gpu():
    rc, out = run(['nvidia-smi', '--query-gpu=name,utilization.gpu,memory.used,memory.total,temperature.gpu',
                   '--format=csv,noheader,nounits'], timeout=5)
    if rc != 0 or not out.strip():
        return None
    p = [x.strip() for x in out.splitlines()[0].split(',')]
    try:
        return {'name': p[0], 'util': int(p[1]), 'mem_used': int(p[2]), 'mem_total': int(p[3]), 'temp': int(p[4])}
    except (IndexError, ValueError):
        return {'name': p[0]}


def image_present():
    rc, _ = run(['docker', 'image', 'inspect', LEARN_IMAGE], timeout=10)
    return rc == 0


STEP_LINE = re.compile(r'\bstep:(\S+) smpl:')
TQDM = re.compile(r'Training:\s+\d+%\|[^|]*\|\s*(\d+)/(\d+)')
LOSS = re.compile(r'\bloss:([-+0-9.eE]+)')
EXIT_LINE = re.compile(r'^\[omx-panel\] exit (\d+)')


def parse_progress(lines):
    """Training progress from lerobot-train log lines: one 'step:… loss:…' line every LOG_FREQ steps."""
    losses, n, rc, bar = [], 0, None, 0
    for line in lines:
        for m in TQDM.finditer(line):
            bar = int(m.group(1))
        if STEP_LINE.search(line):
            n += 1
            m = LOSS.search(line)
            if m:
                try:
                    losses.append([n * LOG_FREQ, float(m.group(1))])
                except ValueError:
                    pass
        m = EXIT_LINE.match(line)
        if m:
            rc = int(m.group(1))
    return {'step': max(n * LOG_FREQ, bar), 'loss': losses, 'exit': rc}


def learn_container_state():
    rc, out = run(['docker', 'inspect', '-f', '{{.State.Status}}\t{{.State.ExitCode}}\t{{index .Config.Labels "omx.job"}}',
                   LEARN_CONTAINER], timeout=5)
    if rc != 0:
        return None
    status, code, job = (out.strip().split('\t') + ['', '', ''])[:3]
    return {'status': status, 'exit_code': int(code or 0), 'job': job}


def model_label(model: Path) -> str:
    """'act_t1/020000' for a checkpoint, the folder name for an exported model."""
    parts = model.relative_to(WORKSPACE / 'model' / 'lerobot').parts if (WORKSPACE / 'model' / 'lerobot') in model.parents else model.parts[-1:]
    if len(parts) >= 3 and parts[1] == 'checkpoints':
        return f'{parts[0]}/{parts[2]}'
    return '/'.join(parts)


def learn_command(body):
    """(kind, label, script args, meta) for a learning request."""
    kind = body.get('kind')
    if kind == 'train':
        policy = body.get('policy')
        if policy not in omx_lerobot.PRESETS:
            raise BadRequest('정책을 고르세요.')
        ds = host_path(body.get('dataset'))
        if not (ds / 'meta' / 'info.json').exists():
            raise BadRequest('데이터셋을 찾지 못했습니다.')
        name = str(body.get('name') or '')
        if not NAME.match(name):
            raise BadRequest('모델 이름은 영문·숫자·_.- 로 적으세요.')
        out = WORKSPACE / 'model' / 'lerobot' / name
        if out.exists():
            raise BadRequest(f'model/lerobot/{name} 이(가) 이미 있습니다. 다른 이름을 적으세요.')
        preset = omx_lerobot.PRESETS[policy]
        steps = int(body.get('steps') or preset.steps)
        batch = int(body.get('batch_size') or preset.batch_size)
        val = int(body.get('val_episodes') or 0)
        if not 1 <= steps <= 2_000_000 or not 1 <= batch <= 512 or not 0 <= val < 10_000:
            raise BadRequest('스텝, 배치, 평가용 에피소드 수를 확인하세요.')
        args = ['learning/train.py', policy, '--dataset', container_path(ds), '--output', container_path(out),
                '--steps', str(steps), '--batch-size', str(batch)]
        if val:
            args += ['--val-episodes', str(val)]
        return kind, f'학습 {policy} → {name}', args, {'total_steps': steps, 'output': container_path(out)}
    if kind == 'eval':
        model = host_path(body.get('model'))
        ds = host_path(body.get('dataset'))
        if not (model / 'config.json').exists() or not (ds / 'meta' / 'info.json').exists():
            raise BadRequest('모델과 데이터셋을 고르세요.')
        args = ['learning/offline_eval.py', '--model', container_path(model), '--dataset', container_path(ds),
                '--seed', '0']
        return kind, f'오프라인 평가 {model_label(model)}', args, {}
    if kind == 'export':
        model = host_path(body.get('model'))
        if not (model / 'config.json').exists():
            raise BadRequest('내보낼 체크포인트를 고르세요.')
        name = str(body.get('name') or '')
        if not NAME.match(name):
            raise BadRequest('내보낼 이름은 영문·숫자·_.- 로 적으세요.')
        out = WORKSPACE / 'model' / 'lerobot' / name
        if out.exists():
            raise BadRequest(f'model/lerobot/{name} 이(가) 이미 있습니다.')
        args = ['learning/export_cyclo.py', '--model', container_path(model), '--output', container_path(out)]
        return kind, f'내보내기 → {name}', args, {'output': container_path(out)}
    if kind == 'synth':
        name = str(body.get('name') or '')
        if not NAME.match(name):
            raise BadRequest('데이터셋 이름은 영문·숫자·_.- 로 적으세요.')
        out = WORKSPACE / 'lerobot' / name
        if out.exists():
            raise BadRequest(f'lerobot/{name} 이(가) 이미 있습니다.')
        episodes = int(body.get('episodes') or 40)
        task = body.get('task') or 'T1'
        if not 1 <= episodes <= 1000 or task not in omx_lerobot.TASKS:
            raise BadRequest('에피소드 수와 과제를 확인하세요.')
        args = ['learning/make_synthetic_dataset.py', '--root', container_path(out), '--episodes', str(episodes),
                '--task', task]
        return kind, f'시험용 데이터셋 → {name}', args, {'output': container_path(out)}
    raise BadRequest(f'모르는 작업: {kind}')


SEND_LINES = 2000


class Learning:
    def __init__(self):
        self.lock = threading.Lock()
        self.cache = None

    def start(self, body):
        kind, label, args, meta = learn_command(body)
        with self.lock:
            state = learn_container_state()
            if state and state['status'] in ('running', 'created', 'restarting'):
                raise Busy('학습 작업이 이미 실행 중입니다. 끝나거나 중단한 뒤 시작하세요.')
            if not image_present():
                raise Busy(f'학습 이미지 {LEARN_IMAGE} 가 없습니다. Cyclo 폴더에서 '
                           f'GPU_ARCH=<./omx setup 이 정한 값> ./docker/container.sh build-policy lerobot 으로 만드세요.')
            if state:
                run(['docker', 'rm', LEARN_CONTAINER], timeout=30)
            JOBS_DIR.mkdir(parents=True, exist_ok=True)
            jid = time.strftime('%Y%m%d-%H%M%S') + '-' + kind
            log_in = f'{container_path(JOBS_DIR)}/{jid}.log'
            py = ' '.join(shlex.quote(a) for a in ['python', '-u', *args])
            script = (f'set -o pipefail; cd {REPO_IN}; echo "$ {py}" > {log_in}; '
                      f'{py} 2>&1 | tee -a {log_in}; rc=$?; echo "[omx-panel] exit $rc" >> {log_in}; exit $rc')
            hf = CYCLO_DIR / 'docker' / 'huggingface'
            argv = ['docker', 'run', '-d', '--name', LEARN_CONTAINER, '--label', f'omx.job={jid}',
                    '--gpus', 'all', '--ipc', 'host', '--ulimit', 'memlock=-1',
                    '-e', 'PYTHONUNBUFFERED=1',
                    '-v', f'{WORKSPACE}:/workspace', '-v', f'{REPO}:{REPO_IN}:ro']
            if hf.is_dir():
                argv += ['-v', f'{hf}:/root/.cache/huggingface']
            argv += ['--entrypoint', 'bash', LEARN_IMAGE, '-c', script]
            meta = dict(meta, id=jid, kind=kind, label=label, args=args, started=time.time(),
                        command=' '.join(shlex.quote(a) for a in ['python', *args]))
            (JOBS_DIR / f'{jid}.json').write_text(json.dumps(meta, ensure_ascii=False), encoding='utf-8')
            rc, out = run(argv, timeout=60)
            if rc != 0:
                raise Busy('학습 컨테이너를 시작하지 못했습니다. docker 와 NVIDIA 런타임을 확인하세요.')
            return meta

    def stop(self):
        state = learn_container_state()
        if not state or state['status'] != 'running':
            raise BadRequest('실행 중인 학습 작업이 없습니다.')
        run(['docker', 'exec', LEARN_CONTAINER, 'pkill', '-INT', '-f', 'learning/|lerobot-train'], timeout=10)

        def later():
            time.sleep(40)
            s = learn_container_state()
            if s and s['status'] == 'running' and s['job'] == state['job']:
                run(['docker', 'stop', '-t', '10', LEARN_CONTAINER], timeout=30)
        threading.Thread(target=later, daemon=True).start()
        return state['job']

    def jobs(self, limit=30):
        if not JOBS_DIR.is_dir():
            return []
        out = []
        for p in sorted(JOBS_DIR.glob('*.json'), reverse=True)[:limit]:
            m = read_json(p)
            if m:
                out.append(m)
        return out

    def job(self, jid, since=0):
        if not re.fullmatch(r'[0-9]{8}-[0-9]{6}-[a-z]+', jid or ''):
            raise BadRequest('작업 번호가 잘못됐습니다.')
        meta = read_json(JOBS_DIR / f'{jid}.json')
        if not meta:
            raise BadRequest('작업을 찾지 못했습니다.')
        lines, prog = self.read_log(JOBS_DIR / f'{jid}.log')
        state = learn_container_state()
        running = bool(state and state['job'] == jid and state['status'] == 'running')
        start = since if 0 <= since <= len(lines) else 0
        start = max(start, len(lines) - SEND_LINES)   # a long log comes back as its last lines
        return {'meta': meta, 'running': running, 'progress': prog, 'next': len(lines), 'lines': lines[start:]}

    def read_log(self, path):
        """Lines of a job log, a progress bar's carriage-return updates folded into one line, and the progress."""
        try:
            st = path.stat()
        except OSError:
            return [], parse_progress([])
        key = (str(path), st.st_size, st.st_mtime_ns)
        if self.cache and self.cache[0] == key:
            return self.cache[1], self.cache[2]
        with open(path, encoding='utf-8', errors='replace', newline='') as f:   # keep '\r' as written
            text = f.read()
        lines = [ANSI.sub('', line.rstrip('\r').split('\r')[-1]) for line in text.split('\n')]
        if lines and lines[-1] == '':
            lines.pop()
        # Progress also needs the bar updates folded away above, so read them from the raw text.
        prog = parse_progress(text.replace('\r', '\n').split('\n'))
        self.cache = (key, lines, prog)
        return lines, prog


LEARN = Learning()


# ---------------------------------------------------------------- HTTP

CONTENT_TYPES = {'.html': 'text/html; charset=utf-8', '.js': 'text/javascript; charset=utf-8',
                 '.css': 'text/css; charset=utf-8', '.svg': 'image/svg+xml'}


class Handler(BaseHTTPRequestHandler):
    protocol_version = 'HTTP/1.1'
    server_version = 'omx-panel'

    def log_message(self, *args):
        pass

    def send_json(self, data, status=200):
        body = json.dumps(data, ensure_ascii=False).encode()
        self.send_response(status)
        self.send_header('Content-Type', 'application/json; charset=utf-8')
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(body)

    def query(self):
        from urllib.parse import parse_qs, urlsplit
        return {k: v[-1] for k, v in parse_qs(urlsplit(self.path).query).items()}

    def do_GET(self):
        path = self.path.split('?', 1)[0]
        try:
            if path in ('/', '/index.html'):
                return self.static('index.html')
            if path.startswith('/static/'):
                return self.static(path[len('/static/'):])
            if path == '/api/info':
                return self.send_json(panel_config())
            if path == '/api/status':
                st = STATUS.get()
                job = JOBS.current
                return self.send_json({'status': st, 'bridge_note': BRIDGE.note,
                                       'job': job.view(len(job.lines) + job.dropped) if job else None})
            if path == '/api/live':
                return self.send_json({'live': BRIDGE.state(), 'server_time': time.time()})
            if path == '/api/job':
                job = JOBS.current
                return self.send_json(job.view(int(self.query().get('since', 0))) if job else None)
            if path.startswith('/camera/') or path.startswith('/snapshot/'):
                return self.camera(path)
            if path == '/api/learn':
                return self.send_json({
                    'datasets': scan_datasets(), 'models': scan_models(), 'jobs': LEARN.jobs(),
                    'container': learn_container_state(), 'image': LEARN_IMAGE, 'image_present': image_present(),
                    'gpu': gpu(), 'presets': {k: {'steps': p.steps, 'batch_size': p.batch_size,
                                                  'pretrained': p.pretrained}
                                              for k, p in omx_lerobot.PRESETS.items()},
                    'tasks': omx_lerobot.TASKS, 'lerobot_server': STATUS.get()['lerobot_server'],
                })
            if path == '/api/learn/job':
                q = self.query()
                return self.send_json(LEARN.job(q.get('id', ''), int(q.get('since', 0))))
            if path == '/api/gpu':
                return self.send_json(gpu())
            self.send_json({'error': '없는 주소입니다.'}, 404)
        except BadRequest as exc:
            self.send_json({'error': str(exc)}, 400)

    def do_POST(self):
        # A page from another site cannot add this header without a CORS preflight, which is never answered.
        if self.headers.get('X-OMX-Panel') != '1':
            return self.send_json({'error': 'forbidden'}, 403)
        try:
            length = int(self.headers.get('Content-Length') or 0)
            body = json.loads(self.rfile.read(length) or b'{}') if length else {}
            if not isinstance(body, dict):
                raise BadRequest('요청 형식이 잘못됐습니다.')
            path = self.path.split('?', 1)[0]
            if path == '/api/run':
                st = STATUS.get(fresh=True)
                if not st['docker']:
                    raise Busy('Docker를 쓸 수 없습니다.')
                label, args = omx_command(body, panel_config(), st)
                job = JOBS.start(label, args)
                return self.send_json(job.view())
            if path == '/api/stop':
                job = JOBS.stop_then('모두 끄기', ['stop', '-y'])
                return self.send_json(job.view())
            if path == '/api/interrupt':
                if JOBS.current and JOBS.current.running:
                    JOBS.current.add('[Ctrl + C]')
                    JOBS.current.interrupt()
                return self.send_json({'ok': True})
            if path == '/api/learn/run':
                return self.send_json(LEARN.start(body))
            if path == '/api/learn/stop':
                return self.send_json({'job': LEARN.stop()})
            self.send_json({'error': '없는 주소입니다.'}, 404)
        except (BadRequest, ValueError, TypeError) as exc:
            self.send_json({'error': str(exc)}, 400)
        except Busy as exc:
            self.send_json({'error': str(exc)}, 409)

    def static(self, name):
        target = (STATIC / name).resolve()
        if STATIC.resolve() not in target.parents or not target.is_file():
            return self.send_json({'error': '없는 파일입니다.'}, 404)
        body = target.read_bytes()
        self.send_response(200)
        self.send_header('Content-Type', CONTENT_TYPES.get(target.suffix, 'application/octet-stream'))
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-cache')
        self.end_headers()
        self.wfile.write(body)

    def camera(self, path):
        kind, _, name = path.strip('/').partition('/')
        if name not in panel_config()['cameras']:
            return self.send_json({'error': '없는 카메라입니다.'}, 404)
        try:
            upstream = urllib.request.urlopen(f'{BRIDGE_URL}/{kind}/{name}', timeout=5)
        except (urllib.error.URLError, OSError):
            return self.send_json({'error': '카메라 영상이 없습니다.'}, 503)
        with upstream:
            self.send_response(200)
            self.send_header('Content-Type', upstream.headers.get('Content-Type', 'image/jpeg'))
            self.send_header('Cache-Control', 'no-store')
            if kind == 'snapshot':
                body = upstream.read()
                self.send_header('Content-Length', str(len(body)))
                self.end_headers()
                self.wfile.write(body)
                return
            self.send_header('Connection', 'close')
            self.end_headers()
            self.close_connection = True
            try:
                while True:
                    chunk = upstream.read1(65536)
                    if not chunk:
                        break
                    self.wfile.write(chunk)
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass


def interrupted(*_):
    raise KeyboardInterrupt


def main():
    # Ctrl + C and SIGTERM both end the server through the cleanup below, even when started in the background.
    signal.signal(signal.SIGINT, interrupted)
    signal.signal(signal.SIGTERM, interrupted)
    threading.Thread(target=BRIDGE.loop, daemon=True).start()
    server = ThreadingHTTPServer((HOST, PORT), Handler)
    server.daemon_threads = True
    shown = 'localhost' if HOST in ('127.0.0.1', '0.0.0.0') else HOST
    print(f'OMX 조작판: http://{shown}:{PORT}', flush=True)
    if HOST != '127.0.0.1':
        print('  이 주소에 닿는 누구나 팔을 켜고 끌 수 있습니다.', flush=True)
    print('  끝낼 때는 Ctrl + C. 조작판을 꺼도 팔과 학습 작업은 그대로입니다.', flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        job = JOBS.current
        if job and job.running:
            print(f'  "{job.label}"이(가) 아직 실행 중이라 끝날 때까지 기다립니다.', flush=True)
            job.proc.wait()
        with BRIDGE.lock:
            if STATUS.get(fresh=True).get('bridge'):
                BRIDGE.stop()


if __name__ == '__main__':
    main()
