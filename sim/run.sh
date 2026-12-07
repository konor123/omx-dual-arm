#!/usr/bin/env bash
# Simulation entry point (sim/README.md). Usage: sim/run.sh <command> [options]
#   setup                 make sim/.venv (uv) and copy the OMX-F meshes
#   view                  viewer + control window: drive the two leaders by hand
#   demo  ...             scripted half-fold demos (python -m omx_sim.demo --help)
#   train ...             ACT training on a recorded dataset (python -m omx_sim.train --help)
#   eval  ...             policy roll-outs and the half-fold table (python -m omx_sim.evaluate --help)
#   ros-leader ...        real leaders (ROS 2) or a recorded file drive the sim (python -m omx_sim.ros_leader --help)
#   rl1 ...               RL1: search the scripted demo's place numbers (python -m omx_sim.cem --help)
#   rl2 ...               RL2: place-correction residual on ACT (python -m omx_sim.residual --help)
#   compare ...           one table of several eval folders, with 95 % intervals (python -m omx_sim.compare --help)
#   test                  unit tests of sim/tests
set -eu
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PY="$HERE/.venv/bin/python"
export PYTHONPATH="$HERE${PYTHONPATH:+:$PYTHONPATH}"
cmd="${1:-}"; [ $# -gt 0 ] && shift
need_env() { [ -x "$PY" ] || { echo "sim/.venv 가 없습니다. sim/run.sh setup 을 먼저 실행하세요." >&2; exit 1; }; }
# Linux: camera images without a window. EGL; under WSL2 Mesa's d3d12 driver puts EGL on the
# NVIDIA GPU (/dev/dxg), otherwise Mesa falls back to llvmpipe on the CPU. Set MUJOCO_GL=osmesa
# (apt install libosmesa6) if EGL is missing. An already set MUJOCO_GL / GALLIUM_DRIVER wins.
headless() {
    [ "$(uname)" = Linux ] || return 0
    export MUJOCO_GL="${MUJOCO_GL:-egl}"
    if [ -e /dev/dxg ] && [ "$MUJOCO_GL" = egl ]; then export GALLIUM_DRIVER="${GALLIUM_DRIVER:-d3d12}"; fi
}
case "$cmd" in
    setup)
        command -v uv >/dev/null || { echo "uv 가 필요합니다: https://docs.astral.sh/uv/" >&2; exit 1; }
        # On the arm PC (ROS 2) use OMX_SIM_SYSTEM_SITE=1 so the venv sees rclpy: ros-leader needs it.
        [ -x "$PY" ] || uv venv --python "${OMX_SIM_PYTHON:-3.12}" ${OMX_SIM_SYSTEM_SITE:+--system-site-packages} "$HERE/.venv"
        uv pip install --python "$PY" -r "$HERE/requirements.txt"
        [ -f "$HERE/assets/omx_f/follower_01_base.stl" ] || "$HERE/fetch_assets.sh" "$@"
        ;;
    view)
        need_env
        case " $* " in *" --snapshot"*) headless; exec "$PY" -m omx_sim.teleop "$@" ;; esac   # no window
        if [ "$(uname)" = Darwin ]; then exec "$HERE/.venv/bin/mjpython" -m omx_sim.teleop "$@"; fi
        exec "$PY" -m omx_sim.teleop "$@"
        ;;
    demo)  need_env; headless; exec "$PY" -m omx_sim.demo "$@" ;;
    train) need_env; exec "$PY" -m omx_sim.train "$@" ;;
    eval)  need_env; headless; exec "$PY" -m omx_sim.evaluate "$@" ;;
    ros-leader) need_env; exec "$PY" -m omx_sim.ros_leader "$@" ;;
    rl1)   need_env; headless; exec "$PY" -m omx_sim.cem "$@" ;;
    rl2)   need_env; headless; exec "$PY" -m omx_sim.residual "$@" ;;
    compare) need_env; exec "$PY" -m omx_sim.compare "$@" ;;
    test)  need_env; headless; cd "$HERE" && exec "$PY" -m pytest -q tests "$@" ;;
    *) sed -n '2,13p' "$0"; exit 1 ;;
esac
