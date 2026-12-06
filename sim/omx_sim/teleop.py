"""Hand control on a PC without arms: a MuJoCo viewer plus a control window.

The control window (Tk, its own process) holds the two leader targets: keys move
the fingertips, sliders set joints. The viewer process ramps the leader shadows to
those targets, and the followers follow the leader joint values through the
collision guard, as on the real table.

    sim/run.sh view                  # macOS: runs under mjpython
    sim/run.sh view --record ep      # also write each episode to a LeRobot dataset (see record.py)
    sim/run.sh view --snapshot out   # no window: save every camera's frames as PNG (see snapshot.py)
"""
from __future__ import annotations

import argparse
import multiprocessing as mp
import os
import sys
import time

import numpy as np

from .leader_input import KEY_HELP, LeaderInput, ramp
from .scene import ARMS, JOINTS, RANGE, START_POSE, SceneConfig, default_guard_file

LEADER_SPEED = 1.5     # rad/s the leader shadow targets may move (a hand on the real leader)

# shared state between the two processes
CMD_NONE, CMD_RESET, CMD_QUIT, CMD_REC_START, CMD_REC_STOP, CMD_REC_DISCARD = range(6)


def control_window(targets, command, status, guard_file):  # pragma: no cover - GUI
    import tkinter as tk
    from tkinter import ttk

    from .kin import arms_from_guard

    kin = arms_from_guard(guard_file)
    inp = LeaderInput(kin, np.array(targets[:]))
    root = tk.Tk()
    root.title('OMX 시뮬레이션 — 리더 조작')
    sliders = []
    updating = {'on': False}

    def push():
        targets[:] = list(inp.q)
        updating['on'] = True
        for i, s in enumerate(sliders):
            s.set(inp.q[i])
        updating['on'] = False
        msg.set(inp.message + ('   [거울 모드]' if inp.mirror else ''))

    def on_slider(i, value):
        if updating['on']:
            return
        inp.set_joint(i, float(value))
        targets[:] = list(inp.q)

    frame = ttk.Frame(root, padding=8)
    frame.grid()
    for k, arm in enumerate(ARMS):
        ttk.Label(frame, text=f'{"왼" if arm == "left" else "오른"}팔 리더 ({arm})').grid(row=0, column=2 * k, columnspan=2)
        for j, joint in enumerate(JOINTS):
            i = 6 * k + j
            lo, hi = RANGE[joint]
            ttk.Label(frame, text=joint).grid(row=1 + j, column=2 * k, sticky='e')
            s = tk.Scale(frame, from_=lo, to=hi, resolution=0.01, orient='horizontal', length=220,
                         command=lambda v, i=i: on_slider(i, v), takefocus=0)
            s.set(inp.q[i])
            s.grid(row=1 + j, column=2 * k + 1)
            sliders.append(s)
    buttons = ttk.Frame(frame)
    buttons.grid(row=8, column=0, columnspan=4, pady=6)

    def key_cmd(sym):
        if inp.key(sym):
            pass
        push()

    def send(cmd):
        command.value = cmd

    ttk.Button(buttons, text='준비 자세 (1)', command=lambda: key_cmd('1')).grid(row=0, column=0)
    ttk.Button(buttons, text='시작 자세 (0)', command=lambda: key_cmd('0')).grid(row=0, column=1)
    ttk.Button(buttons, text='거울 모드 (Tab)', command=lambda: key_cmd('tab')).grid(row=0, column=2)
    ttk.Button(buttons, text='처음 상태로 (Backspace)', command=lambda: send(CMD_RESET)).grid(row=0, column=3)
    ttk.Button(buttons, text='녹화 시작', command=lambda: send(CMD_REC_START)).grid(row=1, column=0)
    ttk.Button(buttons, text='녹화 끝·저장', command=lambda: send(CMD_REC_STOP)).grid(row=1, column=1)
    ttk.Button(buttons, text='녹화 버리기', command=lambda: send(CMD_REC_DISCARD)).grid(row=1, column=2)
    msg = tk.StringVar(value='이 창을 눌러 둔 채 키로 조작합니다. 먼저 1을 눌러 준비 자세로.')
    ttk.Label(frame, textvariable=msg, wraplength=560).grid(row=9, column=0, columnspan=4, sticky='w')
    stat = tk.StringVar()
    ttk.Label(frame, textvariable=stat, foreground='#a33').grid(row=10, column=0, columnspan=4, sticky='w')
    helptext = '\n'.join(f'{a:<34} {b:<10} {c}' for a, b, c in KEY_HELP)
    tk.Label(frame, text=helptext, justify='left', font=('Menlo', 11)).grid(row=11, column=0, columnspan=4, sticky='w')

    def on_key(event):
        if event.keysym == 'BackSpace':
            send(CMD_RESET)
            return 'break'
        key_cmd(event.keysym)
        return 'break'

    root.bind('<KeyPress>', on_key)

    parent = os.getppid()

    def poll():
        if command.value == CMD_QUIT or os.getppid() != parent:   # the viewer is gone
            root.destroy()
            return
        if status[3] > 0.5:          # the simulation was reset: start pose
            inp.q = np.tile(START_POSE, 2)
            status[3] = 0.0
            push()
        gap = status[0]
        rec = '녹화 중' if status[4] > 0.5 else ''
        stat.set(f'두 팔 간격 {gap:.0f} mm   충돌 방지 거부 {int(status[1])}회, 정지 {int(status[2])}회   {rec}')
        root.after(100, poll)

    root.protocol('WM_DELETE_WINDOW', lambda: (send(CMD_QUIT), root.destroy()))
    root.after(100, poll)
    root.focus_force()
    root.mainloop()
    command.value = CMD_QUIT


def main(argv=None):  # pragma: no cover - GUI
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--guard-file', default=default_guard_file())
    ap.add_argument('--no-guard', action='store_true', help='충돌 방지 없이 (시험용)')
    ap.add_argument('--record', metavar='DATASET_DIR', help='녹화 버튼으로 이 LeRobot 데이터셋에 에피소드를 더한다')
    ap.add_argument('--task', default='Fold the towel in half (T1)')
    ap.add_argument('--cameras', default=None, help='카메라 설정 파일 (기본 sim/cameras.yaml)')
    ap.add_argument('--snapshot', metavar='DIR',
                    help='창 없이 카메라마다 프레임을 PNG로 저장하고 끝낸다 (스크립트 반 접기의 시작·들기·놓기)')
    a = ap.parse_args(argv)

    cfg = SceneConfig(guard_file=a.guard_file, **({'cameras_file': os.path.abspath(a.cameras)} if a.cameras else {}))
    if a.snapshot:
        from .snapshot import snapshot
        for p in snapshot(cfg, a.snapshot):
            print(p)
        return 0

    import mujoco
    import mujoco.viewer

    from .env import CONTROL_HZ, TowelSim

    sim = TowelSim(cfg, guard=not a.no_guard)
    m, d = sim.model, sim.data

    ctx = mp.get_context('spawn')
    targets = ctx.Array('d', list(np.tile(START_POSE, 2)))
    command = ctx.Value('i', CMD_NONE)
    status = ctx.Array('d', [0.0] * 5)
    win = ctx.Process(target=control_window, args=(targets, command, status, a.guard_file), daemon=True)
    win.start()

    recorder = None
    if a.record:
        from .record import EpisodeRecorder
        recorder = EpisodeRecorder(a.record, sim, task=a.task)

    leader_target = np.tile(START_POSE, 2)
    max_step = LEADER_SPEED / CONTROL_HZ

    def source(s):
        # The follower takes the leader joint values (joint_trajectory_command_broadcaster).
        return s.leader_q()

    with mujoco.viewer.launch_passive(m, d, show_left_ui=False, show_right_ui=False) as viewer:
        viewer.cam.lookat[:] = (0.0, 0.0, 0.08)
        viewer.cam.distance = 1.25
        viewer.cam.azimuth = 90.0
        viewer.cam.elevation = -35.0
        print('조작 창에서 키로 리더를 움직입니다. 뷰어 창을 닫으면 끝납니다.')
        while viewer.is_running() and win.is_alive() and command.value != CMD_QUIT:
            t0 = time.time()
            cmd = command.value
            if cmd != CMD_NONE:
                command.value = CMD_NONE
                if cmd == CMD_RESET:
                    with viewer.lock():
                        sim.reset()
                    leader_target = np.tile(START_POSE, 2)
                    targets[:] = list(leader_target)
                    status[3] = 1.0
                elif recorder is not None and cmd == CMD_REC_START:
                    recorder.start()
                elif recorder is not None and cmd == CMD_REC_STOP:
                    print(recorder.stop(save=True))
                elif recorder is not None and cmd == CMD_REC_DISCARD:
                    print(recorder.stop(save=False))
            frame_ticks = max(1, int(CONTROL_HZ / 30))
            with viewer.lock():
                for _ in range(frame_ticks):
                    leader_target = ramp(leader_target, np.array(targets[:]), max_step)
                    sim.set_leader_targets(leader_target)
                    sim.advance(1, source)
                    if recorder is not None:
                        recorder.tick()
            viewer.sync()
            gap = sim.arbiter.gap if sim.arbiter is not None else None
            status[0] = -1 if gap is None else gap * 1000
            status[1] = sum(e.kind == 'reject' for e in sim.events)
            status[2] = sum(e.kind == 'stop' for e in sim.events)
            status[4] = 1.0 if (recorder is not None and recorder.active) else 0.0
            spare = frame_ticks / CONTROL_HZ - (time.time() - t0)
            if spare > 0:
                time.sleep(spare)
    command.value = CMD_QUIT
    if recorder is not None:
        recorder.close()
    win.join(timeout=2)
    return 0


if __name__ == '__main__':  # pragma: no cover
    sys.exit(main())
