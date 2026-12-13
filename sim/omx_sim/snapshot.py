"""Camera frames as PNG, without a window: check sim/cameras.yaml by eye.

Runs one scripted half fold (towel in its plan place) and saves every camera of the
camera file at a few moments of it: start, lifted, laid down. The policy images hide
the leader shadows (the real cameras must not see the leaders, PLAN.md 3.5); one
extra frame per camera shows them, to see where they stand relative to the view.

    sim/run.sh view --snapshot sim/out/cam_check
"""
from __future__ import annotations

import os

import numpy as np

MOMENTS = (('start', 0.0), ('lift', 0.45), ('place', 0.72))   # fraction of the scripted fold


def snapshot(cfg, out_dir: str, moments=MOMENTS, seed: int = 0) -> list[str]:
    from PIL import Image, ImageDraw

    from .env import Cameras, TowelSim
    from .expert import HalfFoldExpert
    from .kin import arms_from_guard
    from .rollout import run_trial

    os.makedirs(out_dir, exist_ok=True)
    sim = TowelSim(cfg)
    sim.reset()
    v = sim.towel_vertices()
    expert = HalfFoldExpert(arms_from_guard(cfg.guard_file), {k: v[i] for k, i in sim.corner_ids.items()},
                            np.random.default_rng(seed))
    cams = Cameras(sim)
    names = list(cfg.cameras)
    shots = {}

    def with_leaders():
        cams.option.geomgroup[1] = 1
        imgs = {n: cams.grab(n) for n in names}
        cams.option.geomgroup[1] = 0
        return imgs

    shots['start_with_leaders'] = with_leaders()
    frames = []
    run_trial(sim, lambda t, s: expert(t), expert.duration + 0.4, cams=cams,
              on_frame=lambda s, images: frames.append(images))
    for label, frac in moments:
        shots[label] = frames[min(len(frames) - 1, int(round(frac * (len(frames) - 1))))]
    cams.close()

    paths = []
    for label, imgs in shots.items():
        for n in names:
            p = os.path.join(out_dir, f'{n}_{label}.png')
            Image.fromarray(imgs[n]).save(p)
            paths.append(p)
    # one sheet: a row per moment, a column per camera
    h = max(c.height for c in cfg.cameras.values())
    w = max(c.width for c in cfg.cameras.values())
    pad = 18
    sheet = Image.new('RGB', (w * len(names), (h + pad) * len(shots)), 'white')
    draw = ImageDraw.Draw(sheet)
    for r, (label, imgs) in enumerate(shots.items()):
        for c, n in enumerate(names):
            sheet.paste(Image.fromarray(imgs[n]), (c * w, r * (h + pad) + pad))
            draw.text((c * w + 4, r * (h + pad) + 3), f'{n} / {label}', fill='black')
    p = os.path.join(out_dir, 'sheet.png')
    sheet.save(p)
    paths.append(p)
    return paths
