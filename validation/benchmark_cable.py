# SPDX-License-Identifier: GPL-3.0-or-later
"""Serial cable timings. Run from the repository root with the validation dependencies and psutil."""

import argparse
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import platform
import statistics
import sys
import tempfile
import time

import numpy as np
import psutil

import bending_rig as rig

ROOT = Path(__file__).resolve().parents[1]
CASES = ("sag12", "sag24", "sag32", "sag48", "axial32", "elastic20", "set20", "twist32", "patch", "coil")


def cpu_sample():
    """Machine capacity, busy time and process CPU time, in seconds."""
    host = psutil.cpu_times()
    own = psutil.Process().cpu_times()
    # On Windows system includes irq and dpc. On Linux user includes guest.
    busy = sum(getattr(host, k, 0) for k in ("user", "nice", "system"))
    if sys.platform.startswith("linux"):
        busy += host.irq + host.softirq + host.steal
    return busy + host.idle + getattr(host, "iowait", 0), busy, own.user + own.system


def other_cpu_pct(before, after):
    """Machine capacity busy outside this process, including kernel work, in percent."""
    t0, b0, p0 = before
    t, b, p = after
    if t <= t0:
        raise RuntimeError("CPU counters unavailable")
    return 100 * max(0, b - b0 - (p - p0)) / (t - t0)


class MeasuredCable(rig.Cable):
    """Retain the rig's actual World for native substep counters."""

    def world(self, *args, **kwargs):
        self.last_world = super().world(*args, **kwargs)
        return self.last_world


def run_fixture(case):
    bays = int(case[-2:])
    length = {12: 0.15, 24: 0.15, 32: 0.16, 48: 0.15, 20: 0.2}[bays]
    with tempfile.TemporaryDirectory() as folder:
        cable = MeasuredCable(length=length, segment=length / bays, directory=Path(folder))
        start = time.perf_counter()
        if case.startswith("sag"):
            value, theory = rig.cantilever_sag(cable)
            result = dict(sag_m=value, theory_m=theory)
        elif case == "axial32":
            result = dict(force_N=rig.axial_reaction(cable, (length - length / bays) / cable.ea))
        elif case == "twist32":
            result = rig.twist_test(cable)
        elif case == "elastic20":
            result = rig.bend_test(cable, 0.3, increments=40)
        elif case == "set20":
            result = rig.bend_test(cable, 0.07, increments=80)
        else:
            raise ValueError(case)
        wall = time.perf_counter() - start
        w = cable.last_world
        stats = w.stats()
        if (stats["beams_broken"] or stats["steps"] <= 0 or not np.isfinite(w.velocities()).all()
                or not np.max(np.abs(w.positions())) < 2):
            raise RuntimeError(f"Invalid final state for {case}")
        return dict(steps=stats["steps"], step_us=w.step * 1e6, sim_s=stats["steps"] * w.step,
                    wall_s=wall, result=result)


def run_demo(case):
    """Time only mj_step, reporting OpenBeam substeps per instance for the full demo."""
    import ctypes
    from unittest.mock import patch

    import mujoco
    from bending_rig import core

    if not __debug__:
        raise RuntimeError("Demo checks require Python assertions (run without -O)")
    folder = ROOT / "mujoco"
    with patch.object(sys, "path", [str(folder), str(folder / "tests"), *sys.path]):
        import cable_demo
        import coil_demo
        import demo
        import test_cable_demos as checks

    run, check = {
        "patch": (cable_demo.run, checks.test_patching_threads_the_ring_without_damage),
        "coil": (coil_demo.run, checks.test_coil_memory_matches_fibre_theory),
    }[case]
    lib = demo.load_plugin()
    lib.ob_world_get_stats.argtypes = [ctypes.c_void_p, ctypes.POINTER(core.Stats)]
    lib.ob_world_get_stats.restype = None
    step = mujoco.mj_step
    wall_s = sim_s = 0.0
    host_steps = 0
    counts = []

    def timed_step(model, data):
        nonlocal wall_s, sim_s, host_steps
        before = data.time
        start = time.perf_counter()
        step(model, data)
        wall_s += time.perf_counter() - start
        if not data.time > before:
            raise RuntimeError(f"{case} failed to advance at {before} s")
        sim_s = data.time
        host_steps += 1
        counts.clear()
        for i in range(model.nplugin):
            pos, vel, _ = demo.soft_body(lib, data, i)
            if not (np.isfinite(vel).all() and np.max(np.abs(pos)) < 2):
                raise RuntimeError(f"{case} instance {i} unstable at {sim_s} s")
            world = lib.openbeam_mujoco_world(data._address, i)
            stats = core.Stats()
            lib.ob_world_get_stats(world, ctypes.byref(stats))
            counts.append((stats.steps, lib.ob_world_get_step(world)))

    # coil_demo imports its theory reference via a temporary sys.path addition.
    with patch.object(sys, "path", sys.path.copy()), patch.object(mujoco, "mj_step", timed_step):
        result = run()
    check(result)
    result.pop("realtime_factor", None)  # Includes the guards, unlike wall_s.
    if len(set(counts)) != 1 or counts[0][0] <= 0 or not counts[0][1] > 0:
        raise RuntimeError(f"Missing or inconsistent OpenBeam substeps for {case}: {counts}")
    steps, step_s = counts[0]
    return dict(steps=steps, step_us=step_s * 1e6, sim_s=sim_s, wall_s=wall_s,
                host_steps=host_steps, instances=len(counts), result=result)


def summary(rows):
    values = [row["wall_s"] for row in rows]
    mean = statistics.mean(values)
    sd = statistics.stdev(values) if len(rows) > 1 else None
    return dict(n=len(rows), flagged=sum(row["busy"] for row in rows), mean_s=mean, sample_sd_s=sd,
                cv_pct=100 * sd / mean if sd is not None else None,
                mean_sim_per_wall=statistics.mean(row["sim_per_wall"] for row in rows))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path, help="new JSON Lines log")
    parser.add_argument("--cases", nargs="+", choices=CASES, default=CASES)
    parser.add_argument("--repeats", type=int, default=5)
    parser.add_argument("--busy-pct", type=float, default=5, help="flag above this percent of machine capacity")
    parser.add_argument("--retries", type=int, default=0, help="extra CPU samples to try before a flagged start")
    args = parser.parse_args()
    if args.retries < 0 or args.repeats < 1 or len(set(args.cases)) != len(args.cases) or not 0 <= args.busy_pct <= 100:
        parser.error("choose distinct cases, positive repeats, nonnegative retries and a percentage in [0, 100]")
    cpu = platform.processor()
    if sys.platform == "win32":
        import winreg
        with winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE, r"HARDWARE\DESCRIPTION\System\CentralProcessor\0") as key:
            cpu = winreg.QueryValueEx(key, "ProcessorNameString")[0].strip()
    with args.output.open("x", encoding="utf-8") as log:
        def emit(event, **data):
            record = dict(utc=datetime.now(timezone.utc).isoformat(), event=event, **data)
            line = json.dumps(record, allow_nan=False, default=lambda x: x.item())
            print(line, file=log, flush=True)
            print(line, flush=True)

        files = [Path(__file__), ROOT / "assets/make_cable.py", Path(rig.__file__)]
        files += [Path(os.environ[k]) for k in ("OPENBEAM_CORE_DLL", "OPENBEAM_MUJOCO_PLUGIN") if k in os.environ]
        emit("machine", host=platform.node(), cpu=cpu, logical=psutil.cpu_count(), system=platform.platform(),
             python=sys.version, argv=sys.argv, busy_pct=args.busy_pct,
             sha256={str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in files})
        rows = {case: [] for case in args.cases}
        for repeat in range(1, args.repeats + 1):
            for case in args.cases:
                for attempt in range(args.retries + 1):
                    before = cpu_sample()
                    time.sleep(1)
                    load = other_cpu_pct(before, cpu_sample())
                    info = dict(case=case, repeat=repeat, other_cpu_pct=load, busy=load > args.busy_pct)
                    if not info["busy"] or attempt == args.retries:
                        break
                    emit("waiting", **info)
                emit("start", **info)
                before = cpu_sample()
                data = run_demo(case) if case in ("patch", "coil") else run_fixture(case)
                data["during_other_cpu_pct"] = other_cpu_pct(before, cpu_sample())
                row = dict(**info, **data, sim_per_wall=data["sim_s"] / data["wall_s"])
                emit("run", **row)
                rows[case].append(row)
        for case, samples in rows.items():
            emit("summary", case=case, **summary(samples))


if __name__ == "__main__":
    main()
