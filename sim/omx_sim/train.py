"""Train LeRobot ACT on an omx_dual dataset (simulated or converted from a real recording).

Runs `lerobot-train` with the settings of PLAN.md 3단계 8번 (chunk 50, batch 8) and
a short step count, only to show that the loop closes. The same command trains
on a real omx_dual dataset: pass its folder as --dataset.

    sim/run.sh train --dataset sim/out/ds_t1 --out sim/out/act_t1 --steps 3000
"""
from __future__ import annotations

import argparse
import os
import shutil
import subprocess
import sys


def device() -> str:
    import torch
    if torch.cuda.is_available():
        return 'cuda'
    if torch.backends.mps.is_available():
        return 'mps'
    return 'cpu'


def command(dataset: str, out: str, steps: int, batch: int, chunk: int, dev: str, workers: int,
            repo_id: str = 'local/omx_dual_sim', save_freq: int | None = None) -> list[str]:
    exe = shutil.which('lerobot-train') or os.path.join(os.path.dirname(sys.executable), 'lerobot-train')
    return [
        exe,
        f'--dataset.repo_id={repo_id}',
        f'--dataset.root={os.path.abspath(dataset)}',
        '--policy.type=act',
        f'--policy.device={dev}',
        f'--policy.chunk_size={chunk}',
        f'--policy.n_action_steps={chunk}',
        '--policy.push_to_hub=false',
        f'--batch_size={batch}',
        f'--steps={steps}',
        f'--save_freq={save_freq or steps}',
        '--log_freq=100',
        f'--num_workers={workers}',
        f'--output_dir={os.path.abspath(out)}',
        '--job_name=omx_dual_sim_act',
        '--trackio.enable=false',
        '--dataset.video_backend=pyav',   # torchcodec needs FFmpeg libraries, PyAV does not
    ]


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--dataset', required=True)
    ap.add_argument('--out', required=True, help='new output folder (lerobot-train refuses an existing one)')
    ap.add_argument('--steps', type=int, default=3000)
    ap.add_argument('--batch', type=int, default=8)
    ap.add_argument('--chunk', type=int, default=50)
    ap.add_argument('--device', default=None, help='cuda, mps or cpu (default: what is available)')
    ap.add_argument('--workers', type=int, default=4)
    ap.add_argument('--save-freq', type=int, default=None,
                    help='keep a checkpoint every N steps (default: only the last), to pick one by evaluation')
    ap.add_argument('--dry-run', action='store_true', help='print the command only')
    a, extra = ap.parse_known_args(argv)
    cmd = command(a.dataset, a.out, a.steps, a.batch, a.chunk, a.device or device(), a.workers,
                  save_freq=a.save_freq) + extra
    print(' '.join(cmd), flush=True)
    if a.dry_run:
        return 0
    env = dict(os.environ)
    env.setdefault('PYTORCH_ENABLE_MPS_FALLBACK', '1')
    return subprocess.call(cmd, env=env)


if __name__ == '__main__':
    sys.exit(main())
