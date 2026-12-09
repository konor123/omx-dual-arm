"""RobustPool: a dead worker does not hang the map (2026-12-09 rl2 train stood still for two hours)."""
import os

from omx_sim.pool import RobustPool


def die_once(job):
    """Kills its own worker the first time it sees job 2 (marker file), else squares the number."""
    n, marker = job
    if n == 2 and not os.path.exists(marker):
        open(marker, 'w').close()
        os._exit(1)
    return n * n


def test_dead_worker_is_retried_in_a_new_pool(tmp_path):
    marker = str(tmp_path / 'died')
    seen = []
    with RobustPool(2, timeout_s=8.0, retries=2) as pool:
        out = pool.map(die_once, [(n, marker) for n in range(5)], on_result=seen.append)
        assert pool.restarts == 1
    assert out == [0, 1, 4, 9, 16]
    assert sorted(seen) == [0, 1, 4, 9, 16]
    assert os.path.exists(marker)


def test_no_restart_when_all_finish(tmp_path):
    with RobustPool(2, timeout_s=30.0) as pool:
        assert pool.map(die_once, [(n, str(tmp_path / 'x')) for n in (0, 1, 3)]) == [0, 1, 9]
        assert pool.restarts == 0
