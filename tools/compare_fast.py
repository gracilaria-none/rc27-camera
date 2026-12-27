"""Compare installed ROS packages on identical inputs, without sensor pacing.

Run in an isolated Humble environment. Map comparison also requires a built V3.
"""
import argparse
from dataclasses import asdict
from importlib import import_module
import json
from pathlib import Path
from statistics import median
import subprocess
import sys
from tempfile import TemporaryDirectory
from time import perf_counter_ns, process_time_ns

import numpy as np


def summary(samples, cpu):
    times = np.array(samples) / 1000.
    return dict(frames=len(times), mean_us=float(times.mean()), p50_us=float(np.median(times)),
                p95_us=float(np.percentile(times, 95)), cpu_us=cpu/len(times)/1000.)


def compare(name, original, updated):
    ratio = original['mean_us']/updated['mean_us']
    return dict(case=name, baseline=original, optimized=updated, speedup=ratio,
                target_met=ratio >= 10.)


def paired(name, data, factory, repeat):
    # Time actual work only. Never time input rendering or output comparison.
    # Recreate trackers for every pass and reverse the order on every frame.
    samples = [[], []]
    cpu = [0, 0]
    for cycle in range(repeat):
        methods = [factory(False), factory(True)]
        for method in methods:
            for frame in data[:5]:
                method(frame)
        methods = [factory(False), factory(True)]
        for i, frame in enumerate(data):
            results = [None, None]
            for j in ((0, 1) if (i+cycle)%2 else (1, 0)):
                cpu_start = process_time_ns()
                start = perf_counter_ns()
                results[j] = methods[j](frame)
                elapsed = perf_counter_ns()-start
                cpu[j] += process_time_ns()-cpu_start
                samples[j].append(elapsed)
            # Serialization is deliberately outside both timers. IEEE NaNs
            # mark invalid depth and must occur in exactly the same fields.
            a, b = [json.dumps(r(), sort_keys=True, default=float) for r in results]
            if a != b:
                raise AssertionError(f'{name}, frame {i}: {a[:800]} != {b[:800]}')
    return compare(name, *(summary(s, c) for s, c in zip(samples, cpu)))


def arm(repeat):
    from rgbd_cube_and_tower_arm.benchmark import Camera, frames
    camera = Camera()

    def factory(fast):
        package = 'rgbd_cube_and_tower_arm' + ('_fast' if fast else '')
        core = import_module(package+'.detector').Detector()

        def run(frame):
            objects = core.detect(*frame, camera)
            return lambda: ([asdict(obj) for obj in objects], core.last_status,
                            core.last_supports, core.last_stats['discarded'],
                            core.last_stats['candidates'])
        return run

    data = [(rgb, z) for _, rgb, z, _ in frames(120, camera)]
    return paired('arm', data, factory, repeat)


def grasp(repeat, noisy):
    from grasp_detector.sim_camera import make_frame, SCENARIOS

    def factory(fast):
        package = 'grasp_detector' + ('_fast' if fast else '')
        observe = import_module(package+'.vision').observe
        tracker = import_module(package+'.tracking').GraspTracker()

        def run(frame):
            bgr, depth, lifted = frame
            obs = observe(bgr, depth)
            state = tracker.update(obs, lifted)
            return lambda: (asdict(obs), asdict(state))
        return run

    rng = np.random.default_rng(2027)
    data = []
    for scenario in SCENARIOS:
        for i in range(16):
            bgr, z, lifted = make_frame(scenario, i/4.)
            if noisy:
                bgr = np.clip(bgr.astype(np.int16) + rng.integers(
                    -12, 13, bgr.shape, dtype=np.int16), 0, 255).astype(np.uint8)
                z = np.where(z, z.astype(np.int32)+rng.integers(-5, 6, z.shape), 0).astype(np.uint16)
                z[rng.random(z.shape)<.03] = 65535
                if i%2:
                    bad = z == 65535
                    z = z.astype(np.float32) / 1000
                    z[bad] = np.nan
            data.append((bgr, z, lifted))
    return paired('grasp_noise' if noisy else 'grasp', data, factory, repeat)


def mapping(repeat):
    path = Path(__file__).resolve().parents[1]/'src/robocon_map_v4/bench/replay.py'
    for case in ('vga', 'hd', 'busy', 'json', 'motion', 'steady'):
        versions = ('v3', 'v4')
        with TemporaryDirectory() as td:
            traces = []
            for v in versions:
                trace = Path(td)/v
                subprocess.run([sys.executable, str(path), v, case, '--frames', '160',
                                '--trace', str(trace)], check=True, stdout=subprocess.DEVNULL)
                traces.append(json.loads(trace.read_text()))
            if len(traces[0]) != 100 or traces[0] != traces[1]:
                raise AssertionError(f'{case}: state, objects, grasp or pose differs')
        for gui in ([False, True] if case in ('busy', 'motion', 'steady') else [False]):
            samples = {v: [] for v in versions}
            for i in range(repeat):
                for v in (versions[::-1] if i%2 else versions):
                    cmd = [sys.executable, str(path), v, case, '--frames', '400']
                    output = subprocess.check_output(cmd+(['--gui'] if gui else []), text=True)
                    record = json.loads(output.strip().splitlines()[-1])
                    samples[v].append(dict(frames=400, mean_us=record['mean_us'],
                                           p50_us=record['total_us'], p95_us=record['total_p95_us'],
                                           cpu_us=record['cpu_us']))
            def aggregate(records):
                return {k: median(row[k] for row in records) for k in records[0]}
            yield compare('map_'+case+('_gui' if gui else ''),
                          *(aggregate(samples[v]) for v in versions))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('scope', choices=['arm', 'grasp', 'map', 'all'])
    parser.add_argument('--repeat', type=int, default=3)
    parser.add_argument('--require-10x', action='store_true')
    args = parser.parse_args()
    if args.repeat < 1:
        parser.error('positive repeat count required')
    results = []
    if args.scope in ('arm', 'all'):
        results.append(arm(args.repeat))
    if args.scope in ('grasp', 'all'):
        results.extend(grasp(args.repeat, noise) for noise in (False, True))
    if args.scope in ('map', 'all'):
        results.extend(mapping(args.repeat))
    print(json.dumps(dict(repeat=args.repeat, results=results), indent=2))
    if args.require_10x and not all(item['target_met'] for item in results):
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
