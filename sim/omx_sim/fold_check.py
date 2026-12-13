"""Half-fold (T1) judgement on the simulated towel, with the SPEC-400 4.4 rules.

* Frame: the first frame in which both grippers are open and both fingertips are
  at least release_gap_mm (half_fold_release_gap_mm, 50 mm) from the towel.
* Pass: each moved corner (far-left, far-right) lies within tol_mm
  (half_fold_tol_mm, 15 mm) of its matching near corner, in the table plane.
* The towel stays on the mat; a trial the collision guard stopped fails.

Also reported: the top-view area of the towel over its flat area (0.5 is an
exact half fold) and the share of the far half lying over the near half.
"""
from __future__ import annotations

import numpy as np

HALF_FOLD_TOL_MM = 15.0
RELEASE_GAP_MM = 50.0
GRIPPER_OPEN = 0.3      # rad; above this a gripper counts as open (upstream: 0 closed, 1 open)


def triangles(nx: int, ny: int) -> np.ndarray:
    """(T, 3) vertex indices of the grid (index = ix * ny + iy)."""
    out = []
    for ix in range(nx - 1):
        for iy in range(ny - 1):
            a, b, c, d = ix * ny + iy, (ix + 1) * ny + iy, ix * ny + iy + 1, (ix + 1) * ny + iy + 1
            out += [(a, b, d), (a, d, c)]
    return np.array(out)


def covered(points_xy: np.ndarray, tris: np.ndarray, verts_xy: np.ndarray) -> np.ndarray:
    """Boolean mask of points that lie inside any triangle (top view)."""
    inside = np.zeros(len(points_xy), bool)
    p = points_xy
    for t in tris:
        a, b, c = verts_xy[t]
        lo, hi = np.minimum(np.minimum(a, b), c), np.maximum(np.maximum(a, b), c)
        sel = np.where(~inside & np.all(p >= lo, axis=1) & np.all(p <= hi, axis=1))[0]
        if not len(sel):
            continue
        v0, v1, v2 = c - a, b - a, p[sel] - a
        d00, d01, d11 = v0 @ v0, v0 @ v1, v1 @ v1
        d20, d21 = v2 @ v0, v2 @ v1
        den = d00 * d11 - d01 * d01
        if abs(den) < 1e-18:
            continue
        u = (d11 * d20 - d01 * d21) / den
        v = (d00 * d21 - d01 * d20) / den
        inside[sel[(u >= -1e-9) & (v >= -1e-9) & (u + v <= 1 + 1e-9)]] = True
    return inside


def top_area(verts: np.ndarray, nx: int, ny: int, cell: float = 0.0025) -> float:
    xy = verts[:, :2]
    lo, hi = xy.min(axis=0), xy.max(axis=0)
    gx = np.arange(lo[0], hi[0] + cell, cell)
    gy = np.arange(lo[1], hi[1] + cell, cell)
    pts = np.stack(np.meshgrid(gx, gy), -1).reshape(-1, 2)
    return float(covered(pts, triangles(nx, ny), xy).sum() * cell * cell)


def released(tcps, grippers, verts, gap_mm: float = RELEASE_GAP_MM) -> bool:
    """Both grippers open and both fingertips at least gap_mm from every towel vertex."""
    for tcp, g in zip(tcps, grippers):
        if g < GRIPPER_OPEN:
            return False
        if np.min(np.linalg.norm(verts - np.asarray(tcp), axis=1)) * 1000 < gap_mm:
            return False
    return True


def half_fold(verts, corners: dict, nx: int, ny: int, mat_x, mat_y, flat_area: float,
              tol_mm: float = HALF_FOLD_TOL_MM) -> dict:
    v = np.asarray(verts)
    err_l = float(np.linalg.norm(v[corners['far_left'], :2] - v[corners['near_left'], :2]) * 1000)
    err_r = float(np.linalg.norm(v[corners['far_right'], :2] - v[corners['near_right'], :2]) * 1000)
    on_mat = bool(np.all((v[:, 0] >= mat_x[0] / 1000) & (v[:, 0] <= mat_x[1] / 1000)
                         & (v[:, 1] >= mat_y[0] / 1000) & (v[:, 1] <= mat_y[1] / 1000)))
    area_ratio = top_area(v, nx, ny) / flat_area
    # far half (iy >= ny/2) lying over the near half's footprint
    far = np.array([ix * ny + iy for ix in range(nx) for iy in range(ny) if iy > (ny - 1) / 2])
    near_tris = np.array([t for t in triangles(nx, ny) if max(t % ny) <= (ny - 1) / 2])
    over = covered(v[far, :2], near_tris, v[:, :2]).mean() if len(far) else 0.0
    vec_l = (v[corners['far_left'], :2] - v[corners['near_left'], :2]) * 1000
    vec_r = (v[corners['far_right'], :2] - v[corners['near_right'], :2]) * 1000
    return {
        'edge_vec_left_mm': [round(float(x), 1) for x in vec_l],
        'edge_vec_right_mm': [round(float(x), 1) for x in vec_r],
        'edge_err_left_mm': round(err_l, 1),
        'edge_err_right_mm': round(err_r, 1),
        'on_mat': on_mat,
        'area_ratio': round(area_ratio, 3),
        'far_over_near': round(float(over), 3),
        'half_fold': 'pass' if (err_l <= tol_mm and err_r <= tol_mm and on_mat) else 'fail',
    }
