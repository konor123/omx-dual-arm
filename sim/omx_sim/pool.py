"""A process pool whose map does not hang when a worker dies.

multiprocessing.Pool waits forever for the result of a job whose worker process died
(on 2026-12-09 a worker of `rl2 train` lost its d3d12 render device under WSL2 and the
run stood still for two hours). RobustPool gives every batch a deadline; jobs not done
by then are run again in a fresh pool. Simulation trials are deterministic per seed, so
running one again gives the same result.
"""
from __future__ import annotations

import multiprocessing as mp
import sys
import time


class RobustPool:

    def __init__(self, workers: int, timeout_s: float = 3600.0, retries: int = 2):
        self.workers, self.timeout_s, self.retries = workers, timeout_s, retries
        self.pool = None
        self.restarts = 0

    def _ensure(self):
        if self.pool is None:
            self.pool = mp.get_context('spawn').Pool(self.workers)

    def map(self, fn, jobs, on_result=None) -> list:
        """fn(job) for every job, results in job order. on_result(result) as each one arrives."""
        jobs = list(jobs)
        results = [None] * len(jobs)
        todo = list(range(len(jobs)))
        for attempt in range(self.retries + 1):
            self._ensure()
            pending = {i: self.pool.apply_async(fn, (jobs[i],)) for i in todo}
            deadline = time.time() + self.timeout_s
            while pending and time.time() < deadline:
                for i in [i for i, r in pending.items() if r.ready()]:
                    results[i] = pending.pop(i).get()      # a worker's exception is raised here
                    if on_result is not None:
                        on_result(results[i])
                time.sleep(0.5)
            if not pending:
                return results
            todo = sorted(pending)
            self.restarts += 1
            print(f'[RobustPool] {len(todo)}개 일이 {self.timeout_s:.0f}초 안에 끝나지 않음 (일꾼이 죽었을 수 있음). '
                  f'새 일꾼으로 다시 함 ({attempt + 1}/{self.retries})', file=sys.stderr, flush=True)
            self.close(terminate=True)
        raise RuntimeError(f'{len(todo)} jobs did not finish after {self.retries} restarts')

    def close(self, terminate=False):
        if self.pool is not None:
            (self.pool.terminate if terminate else self.pool.close)()
            self.pool.join()
            self.pool = None

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close(terminate=exc[0] is not None)
