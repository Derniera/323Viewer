"""Process pool whose workers stay on one core each. The solid library starts as many threads as it sees cores;
seven workers with seven threads each only get in each other's way (load 80 on 8 cores, checks twice as slow)."""
import os, multiprocessing as mp
from concurrent.futures import ProcessPoolExecutor as _P


def _pin(c):
    with c.get_lock(): k = c.value; c.value += 1
    cores = sorted(os.sched_getaffinity(0)); os.sched_setaffinity(0, {cores[k % len(cores)]})


def ProcessPoolExecutor(n, **kw):
    ctx = kw.get('mp_context') or mp.get_context(); return _P(n, initializer=_pin, initargs=(ctx.Value('i', 0),), **kw)
