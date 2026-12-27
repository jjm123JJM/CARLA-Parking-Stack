"""一次规划调用内的诊断，计时信息不参与求解。"""
from contextlib import contextmanager
from contextvars import ContextVar
from time import perf_counter

_active = ContextVar("planning_metrics", default=None)


@contextmanager
def profile():
    stats = dict(
        expanded=0,
        rs_calls=0,
        rs_paths=0,
        checks=0,
        attempts=0,
        space_s=0.0,
        field_s=0.0,
        search_s=0.0,
        check_s=0.0,
        solve_s=0.0,
        sweep_s=0.0,
    )
    token = _active.set(stats)
    start = perf_counter()
    try:
        yield stats
    finally:
        stats["total_s"] = perf_counter() - start
        _active.reset(token)


def add(key, value=1):
    stats = _active.get()
    if stats is not None:
        stats[key] += value


@contextmanager
def timing(key):
    start = perf_counter()
    try:
        yield
    finally:
        add(key, perf_counter() - start)
