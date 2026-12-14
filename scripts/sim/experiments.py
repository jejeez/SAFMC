#!/usr/bin/env python3
"""Run the step 2 comparisons on many arenas. Results are appended, so it can be stopped and resumed.

    python3 scripts/sim/experiments.py OUTPUT_DIR [--arenas 30] [--workers 2]
    python3 scripts/sim/experiments.py OUTPUT_DIR --summary
"""
import argparse
import json
import multiprocessing
import os
import subprocess
import sys
import time
from pathlib import Path

os.environ.setdefault('OMP_NUM_THREADS', '1')
import numpy as np                                               # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from sim.run import run                                          # noqa: E402

NO_STICK = {'hysteresis': 0.0, 'dwell': 0.0}
AHEAD = {'lookahead': False}            # step 2 comparisons face forward
# name: (exploration settings, stop once this fraction is covered)
CONFIGS = {
    'gain1': ({'min_gain': 1}, None),                # the chosen rule, run to the end
    'gain10': ({'min_gain': 10}, None),
    'gain25': ({'min_gain': 25}, None),
    'discount-nostick': (dict(NO_STICK), 0.99),
    'nearest': ({'rule': 'nearest'}, 0.99),
    'nearest-nostick': (dict(NO_STICK, rule='nearest'), 0.99),
    'weighted': ({'rule': 'weighted'}, 0.99),
    'weighted-nostick': (dict(NO_STICK, rule='weighted'), 0.99),
    'ratio': ({'rule': 'ratio'}, 0.99),
    'ratio-nostick': (dict(NO_STICK, rule='ratio'), 0.99),
}
CONFIGS = {name: (dict(AHEAD, **changes), stop) for name, (changes, stop) in CONFIGS.items()}
# Step 3: the same as gain1 and gain10, with the yaw look-ahead.
CONFIGS['look-gain1'] = ({'min_gain': 1, 'lookahead': True}, None)
CONFIGS['look-gain10'] = ({'min_gain': 10, 'lookahead': True}, None)
CONFIGS['gain30'] = ({'min_gain': 30, 'lookahead': False}, None)
CONFIGS['look-gain30'] = ({'min_gain': 30, 'lookahead': True}, None)


def temperature():
    try:
        return subprocess.run(['vcgencmd', 'measure_temp'], capture_output=True, text=True).stdout.strip()[5:]
    except OSError:
        return '?'


def job(args):
    name, seed, limit = args
    changes, stop_at = CONFIGS[name]
    result = run(seed, changes, time_limit=limit, stop_at=stop_at)
    result['config'] = name
    return result


def load(out):
    file = out / 'runs.jsonl'
    return [json.loads(line) for line in file.read_text().splitlines()] if file.exists() else []


def middle(rows, key):
    """Median over arenas; runs that never got there count as the worst."""
    v = np.array([np.inf if r[key] is None else r[key] for r in rows], float)
    m = np.median(v)
    return '   never' if not np.isfinite(m) else f'{m:8.0f}'


def summary(out):
    rows = load(out)
    lines = ['Medians over arenas. Times in seconds, paths in metres. "99% in" = arenas that reached 99 %.',
             f"{'setup':18s}{'arenas':>7s}{'99% in':>7s}{'t95':>8s}{'t99':>8s}{'path99':>8s}"
             f"{'finished':>9s}{'t end':>8s}{'path':>8s}{'switch':>8s}{'blackl':>8s}{'shifts':>8s}{'close':>8s}"]
    for name, (_, stop_at) in CONFIGS.items():
        r = [x for x in rows if x['config'] == name]
        if not r:
            continue
        full = stop_at is None
        lines.append(
            f"{name:18s}{len(r):7d}{sum(x['t99'] is not None for x in r):7d}{middle(r, 't95')}{middle(r, 't99')}"
            f"{middle(r, 'path99')}"
            + (f"{sum(x['done'] for x in r):9d}{middle(r, 'time')}{middle(r, 'path')}" if full else f"{'':25s}")
            + (f"{middle(r, 'switches')}{middle(r, 'blacklisted')}" if full else f"{'':16s}")
            + f"{sum(x['goal_shifts'] for x in r):8d}{sum(x['close_passes'] for x in r):8d}")
    text = '\n'.join(lines)
    (out / 'summary.txt').write_text(text + '\n')
    return text


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out', type=Path)
    ap.add_argument('--arenas', type=int, default=30)
    ap.add_argument('--workers', type=int, default=2)
    ap.add_argument('--limit', type=float, default=600.0)
    ap.add_argument('--summary', action='store_true')
    ap.add_argument('--only', nargs='+', choices=CONFIGS, default=list(CONFIGS), help='setups to run')
    ap.add_argument('--seeds', nargs='+', type=int, help='arenas to use instead of 0..arenas-1')
    a = ap.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    if not a.summary:
        done = {(r['config'], r['seed']) for r in load(a.out)}
        seeds = a.seeds if a.seeds is not None else range(a.arenas)
        jobs = [(name, seed, a.limit) for seed in seeds for name in a.only if (name, seed) not in done]
        print(f'{len(jobs)} runs to do', flush=True)
        started = time.time()
        with multiprocessing.Pool(a.workers) as pool, open(a.out / 'runs.jsonl', 'a') as f:
            for k, result in enumerate(pool.imap(job, jobs), 1):
                f.write(json.dumps(result) + '\n')
                f.flush()
                print(f"{k}/{len(jobs)} {result['config']} arena {result['seed']} "
                      f"{(time.time() - started) / 60:.0f} min, {temperature()}", flush=True)
    print(summary(a.out))


if __name__ == '__main__':
    main()
