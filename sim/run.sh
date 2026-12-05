#!/usr/bin/env bash
# Simulation entry point (sim/README.md). Usage: sim/run.sh <command> [options]
#   setup                 make sim/.venv (uv) and copy the OMX-F meshes
#   view                  viewer + control window: drive the two leaders by hand
#   demo  ...             scripted half-fold demos (python -m omx_sim.demo --help)
#   train ...             ACT training on a recorded dataset (python -m omx_sim.train --help)
#   eval  ...             policy roll-outs and the half-fold table (python -m omx_sim.evaluate --help)
#   ros-leader ...        real leaders (ROS 2) or a recorded file drive the sim (python -m omx_sim.ros_leader --help)
#   test                  unit tests of sim/tests
set -eu
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PY="$HERE/.venv/bin/python"
export PYTHONPATH="$HERE${PYTHONPATH:+:$PYTHONPATH}"
cmd="${1:-}"; [ $# -gt 0 ] && shift
need_env() { [ -x "$PY" ] || { echo "sim/.venv 가 없습니다. sim/run.sh setup 을 먼저 실행하세요." >&2; exit 1; }; }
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
        if [ "$(uname)" = Darwin ]; then exec "$HERE/.venv/bin/mjpython" -m omx_sim.teleop "$@"; fi
        exec "$PY" -m omx_sim.teleop "$@"
        ;;
    demo)  need_env; exec "$PY" -m omx_sim.demo "$@" ;;
    train) need_env; exec "$PY" -m omx_sim.train "$@" ;;
    eval)  need_env; exec "$PY" -m omx_sim.evaluate "$@" ;;
    ros-leader) need_env; exec "$PY" -m omx_sim.ros_leader "$@" ;;
    test)  need_env; cd "$HERE" && exec "$PY" -m pytest -q tests "$@" ;;
    *) sed -n '2,10p' "$0"; exit 1 ;;
esac
