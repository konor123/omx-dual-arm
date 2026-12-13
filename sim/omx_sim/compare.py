"""One table of several evaluation folders (trials.csv of `sim/run.sh eval`) on the same placements.

For each folder: half-fold passes, 95 % Wilson interval, median worse-corner error,
trials within 25 / 50 mm, and the failure stages. With two or more folders the later
ones are also compared with the first on the placements both ran (paired: passed only
by this one / only by the first, and the exact two-sided sign-test p of those).

    sim/run.sh compare --seeds 50000 50019 act=sim/out/eval_act rl2=sim/out/eval_rl2
"""
from __future__ import annotations

import argparse
import csv
import math
import os
import sys

import numpy as np

from .evaluate import wilson

STAGES = ('grasp', 'carry', 'release', 'off_mat', 'place', 'pass_dragged', 'expert_infeasible', 'guard_stop', 'pass')


def load(folder: str, lo: int | None = None, hi: int | None = None) -> dict[int, dict]:
    with open(os.path.join(folder, 'trials.csv'), encoding='utf-8') as f:
        rows = {int(r['seed']): r for r in csv.DictReader(f)}
    return {s: r for s, r in rows.items() if (lo is None or s >= lo) and (hi is None or s <= hi)}


def worse(r) -> float:
    return max(float(r['edge_err_left_mm']), float(r['edge_err_right_mm']))


def sign_test_p(b: int, c: int) -> float:
    """Exact two-sided binomial (McNemar) p for b vs c discordant pairs."""
    n = b + c
    if n == 0:
        return 1.0
    k = min(b, c)
    p = sum(math.comb(n, i) for i in range(k + 1)) / 2 ** n
    return min(1.0, 2 * p)


def summarize(rows: dict[int, dict]) -> dict:
    n = len(rows)
    k = sum(r['half_fold'] == 'pass' for r in rows.values())
    errs = [worse(r) for r in rows.values()]
    return {'n': n, 'pass': k, 'wilson': wilson(k, n), 'median_mm': float(np.median(errs)) if errs else float('nan'),
            'in25': sum(e <= 25 for e in errs), 'in50': sum(e <= 50 for e in errs),
            'stages': {s: sum(r.get('stage') == s for r in rows.values()) for s in STAGES}}


def table(named: list[tuple[str, dict]]) -> str:
    out = ['| | 통과 | 95 % Wilson | 나쁜 쪽 모서리 오차 중앙값 | 25 mm 안 / 50 mm 안 | 첫 줄과 짝 비교 (이것만 / 첫 줄만, p) |',
           '|---|---|---|---|---|---|']
    first = named[0][1]
    for j, (name, rows) in enumerate(named):
        s = summarize(rows)
        lo, hi = s['wilson']
        pair = '—'
        if j:
            common = sorted(set(rows) & set(first))
            b = sum(rows[x]['half_fold'] == 'pass' and first[x]['half_fold'] != 'pass' for x in common)
            c = sum(rows[x]['half_fold'] != 'pass' and first[x]['half_fold'] == 'pass' for x in common)
            pair = f'{b} / {c}, p = {sign_test_p(b, c):.2f} ({len(common)}곳)'
        out.append(f"| {name} | **{s['pass']} / {s['n']}** | {lo * 100:.0f}–{hi * 100:.0f} % | {s['median_mm']:.1f} mm | "
                   f"{s['in25']} / {s['in50']} | {pair} |")
    out += ['', '| | ' + ' | '.join(STAGES) + ' |', '|---|' + '---|' * len(STAGES)]
    for name, rows in named:
        st = summarize(rows)['stages']
        out.append(f'| {name} | ' + ' | '.join(str(st[x]) for x in STAGES) + ' |')
    return '\n'.join(out)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('folders', nargs='+', help='name=folder (or folder) of an evaluation')
    ap.add_argument('--seeds', type=int, nargs=2, default=None, metavar=('FIRST', 'LAST'),
                    help='only these placement seeds (e.g. 50000 50019 for the 20 places of earlier reports)')
    ap.add_argument('--out', default=None, help='also write the table to this markdown file')
    a = ap.parse_args(argv)
    lo, hi = a.seeds if a.seeds else (None, None)
    named = []
    for item in a.folders:
        name, _, folder = item.rpartition('=')
        named.append((name or os.path.basename(folder.rstrip('/')), load(folder, lo, hi)))
    text = table(named)
    print(text)
    if a.out:
        with open(a.out, 'w', encoding='utf-8') as f:
            f.write(text + '\n')
    return 0


if __name__ == '__main__':
    sys.exit(main())
