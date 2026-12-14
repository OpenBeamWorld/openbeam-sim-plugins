# SPDX-License-Identifier: GPL-3.0-or-later
"""A virtual bend-test machine for OpenBeam cables, and the theory it is checked against.

The rig grips a cable at both ends and bends it under displacement control:
the far grip follows the endpoint of a polygon with uniform turn kappa
times the bay spacing and unstretched neutral-axis chords. The load cell
reads the far grip's torque from the collider wrench. A test loads to 1/R,
then reverses until the moment crosses zero. The curvature there is the
permanent set. Nothing is released, so no release dynamics enter the result.

The theory is a fibre-section model of the same lattice and materials: each
longitudinal beam (the conductors) is a bilinear elastoplastic fibre at its
offset from the bending axis, and each diagonal (the jacket) an elastic one,
at its midpoint's offset and with its inclination. It knows nothing of the
3-D lattice, its shear, its contact or its end effects, so agreement is a real
check, not a restatement.

    python validation/bending_rig.py 0.08 0.05      # bend radii, m
"""

from __future__ import annotations

import json
import math
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "isaacsim/exts/openbeam.isaacsim.softbody/openbeam/isaacsim/softbody"))
import core  # noqa: E402


class Cable:
    """A generated cable: its JBeam, materials and lattice data."""

    def __init__(self, length=0.3, segment=0.01, section=4, extra=(), directory: Path | None = None):
        directory = directory or Path(tempfile.mkdtemp(prefix="openbeam_cable_"))
        self.jbeam = directory / f"cable_n{section}.jbeam"
        out = subprocess.run([sys.executable, str(REPO / "assets/make_cable.py"), "--out", str(self.jbeam),
                              "--length", str(length), "--segment", str(segment), "--section", str(section),
                              "--json", *extra],
                             check=True, capture_output=True, text=True).stdout
        info = json.loads(out)
        self.length, self.segment = info["length_m"], info["segment_m"]
        self.section, self.sections = info["per_section"], info["sections"]
        self.ea, self.ei = info["ea_n"], info["ei_n_m2"]
        self.max_step = info["max_stable_step_s"]
        self.node_damping = info["node_damping_per_s"]
        self.k_diag = info["diagonal_spring_n_m"]
        self.lattice_radius = info["lattice_radius_m"]
        self.materials = self.jbeam.with_suffix(".materials")
        text = self.materials.read_text()
        rows = [l.split() for l in text.splitlines() if l and not l.startswith("#")]
        (_, _, self.area, self.e_long, self.yield_long, self.hard_long, _, _), = [
            tuple(map(float, r)) for r in rows if r[0] != "twist"]
        self.gj = float(text.split("twist elements: GJ")[1].split()[0])     # the cable's, N m^2

    def world(self, gravity=(0.0, 0.0, 0.0)) -> core.World:
        w = core.World(self.jbeam)
        w.load_materials(self.materials)
        w.set_step(self.max_step)
        w.set_node_damping(self.node_damping)
        w.set_gravity(gravity)
        return w

    def centreline(self, w: core.World) -> np.ndarray:
        return w.positions()[: self.sections * self.section].reshape(self.sections, self.section, 3).mean(axis=1)

    def fibres(self):
        """(offset across the bend, area, E, yield stress, hardening, cos of inclination) per fibre."""
        n, r, s = self.section, self.lattice_radius, self.segment
        side = 2 * r * math.sin(math.pi / n)
        cos_phi = s / math.hypot(s, side)
        ang = [math.pi / 2 + (j + 0.5 * (n % 2 == 0)) * 2 * math.pi / n for j in range(n)]
        ys = [r * math.cos(a) for a in ang]
        out = [(y, self.area, self.e_long, self.yield_long, self.hard_long, 1.0) for y in ys]
        e_diag = self.k_diag * math.hypot(s, side) / self.area
        for j in range(n):
            for k in (1, -1):
                out.append((0.5 * (ys[j] + ys[(j + k) % n]), self.area, e_diag, math.inf, 0.0, cos_phi))
        return out

    def theory_moment(self, kappa_path) -> np.ndarray:
        """Bending moment along a curvature history, bilinear fibres with isotropic hardening."""
        fib = self.fibres()
        plastic, accumulated, moments = [0.0] * len(fib), [0.0] * len(fib), []
        for kappa in kappa_path:
            m = 0.0
            for i, (y, a, e, sy, h, c) in enumerate(fib):
                eps = kappa * y * c * c
                trial = e * (eps - plastic[i])
                flow = sy + h * accumulated[i]
                if abs(trial) > flow:
                    dl = (abs(trial) - flow) / (e + h)
                    plastic[i] += math.copysign(dl, trial)
                    accumulated[i] += dl
                    trial = e * (eps - plastic[i])
                m += -a * trial * y * c
            moments.append(m)
        return np.array(moments)

    def theory_set(self, radius: float) -> float:
        """Residual curvature after bending to `radius` and unloading to zero moment."""
        k = 1.0 / radius
        path = np.r_[np.linspace(0, k, 400), np.linspace(k, -k, 800)]
        m = self.theory_moment(path)
        for i in range(400, len(path) - 1):
            if np.sign(m[i]) != np.sign(m[i + 1]):
                return path[i] + (path[i + 1] - path[i]) * (0 - m[i]) / (m[i + 1] - m[i])
        return 0.0


def bend_test(cable: Cable, radius: float, increments: int = 100, settle: float = 0.004) -> dict:
    """Load to 1/radius and unload to zero moment; returns the peak moment, the set and the counters."""
    w = cable.world()
    grip = (0.002, 0.002, 0.002)
    clamp, end = w.add_collider(core.SHAPE_BOX, grip), w.add_collider(core.SHAPE_BOX, grip)
    seg, sections = cable.segment, cable.sections
    x_end = seg * (sections - 2)
    w.set_collider_state(clamp, (0, 0, 0), (1, 0, 0, 0), (0, 0, 0), (0, 0, 0))
    w.set_collider_state(end, (x_end, 0, 0), (1, 0, 0, 0), (0, 0, 0), (0, 0, 0))
    for k in (0, 1):
        w.attach(f"s{k}_*", clamp)
    for k in (sections - 2, sections - 1):
        w.attach(f"s{k}_*", end)
    span = x_end - seg

    def pose(kappa):
        th = kappa * span
        if abs(th) < 1e-9:
            return (x_end, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)
        # The neutral axis is a polygon. A circular arc of radius 1/kappa
        # would shorten each chord to 2*sin(kappa*seg/2)/kappa. Keep the
        # prescribed turning angle and the unstretched bay length instead.
        rr = seg / (2 * math.sin(kappa * seg / 2))
        return (seg + rr * math.sin(th), rr * (1 - math.cos(th)), 0.0), (math.cos(th / 2), 0, 0, math.sin(th / 2))

    def moment_at(kappa):
        p, q = pose(kappa)
        for _ in range(int(round(settle / 0.001))):
            w.set_collider_state(end, p, q, (0, 0, 0), (0, 0, 0))
            w.advance(0.001)
        return w.collider_wrench(end, p)[1][2]

    def move(k0, k1, dt=0.002):
        # Preserve the ramp duration. A quintic eases velocity and acceleration
        # to zero before the dwell, avoiding an impulse at the load cell.
        # Its peak normalized speed is 15/8. Limit each increment to 0.5 mrad.
        turns = abs(k1 - k0) * span / 0.0005
        duration = max(1, int(turns)) * dt
        substeps = max(2, math.ceil(15 / 8 * turns))
        dt = duration / substeps

        def ramp(t):
            return k0 + (k1 - k0) * t**3 * (10 - 15 * t + 6 * t**2)

        for i in range(substeps):
            a, b = ramp(i / substeps), ramp((i + 1) / substeps)
            pa, qa = pose(a)
            pb, _ = pose(b)
            w.set_collider_state(end, pa, qa, tuple((y - x) / dt for x, y in zip(pa, pb)), (0, 0, (b - a) * span / dt))
            w.advance(dt)

    k_max, dk = 1.0 / radius, 2.0 / (radius * increments)
    k, peak = 0.0, 0.0
    while k < k_max - 1e-12:
        k_next = min(k_max, k + dk)
        move(k, k_next)
        k, peak = k_next, moment_at(k_next)
    m_prev, k_set = peak, float("nan")
    while k > -k_max:
        k_next = k - dk
        move(k, k_next)
        m = moment_at(k_next)
        if np.sign(m) != np.sign(m_prev):
            k_set = k_next + (k - k_next) * (0 - m) / (m_prev - m)
            break
        k, m_prev = k_next, m
    s = w.stats()
    return {"radius": radius, "peak_moment": abs(peak), "set_curvature": k_set,
            "theory_peak_moment": abs(cable.theory_moment(np.linspace(0, k_max, 400))[-1]),
            "theory_set_curvature": cable.theory_set(radius),
            "yielded": s["beams_deformed"], "torn": s["beams_broken"]}


def twist_test(cable: Cable, angle: float = 0.5, seconds: float = 0.5, settle: float = 0.3) -> dict:
    """Grip both ends, turn the far grip about the cable's axis by `angle` and hold: the torque on it
    against St-Venant's GJ angle / length, with GJ the cable's (make_cable.py's EI / 1.4 unless set)."""
    w = cable.world()
    grip = (0.002, 0.002, 0.002)
    clamp, end = w.add_collider(core.SHAPE_BOX, grip), w.add_collider(core.SHAPE_BOX, grip)
    seg, sections = cable.segment, cable.sections
    x_end = seg * (sections - 2)
    w.set_collider_state(clamp, (0, 0, 0), (1, 0, 0, 0), (0, 0, 0), (0, 0, 0))
    w.set_collider_state(end, (x_end, 0, 0), (1, 0, 0, 0), (0, 0, 0), (0, 0, 0))
    for k in (0, 1):
        w.attach(f"s{k}_*", clamp)
    for k in (sections - 2, sections - 1):
        w.attach(f"s{k}_*", end)
    dt, turned = 0.001, 0.0
    for i in range(int(round((seconds + settle) / dt))):
        rate = angle / seconds if i < seconds / dt else 0.0
        w.set_collider_state(end, (x_end, 0, 0), (math.cos(turned / 2), math.sin(turned / 2), 0, 0), (0, 0, 0),
                             (rate, 0, 0))
        w.advance(dt)
        turned = min(angle, turned + rate * dt)
    torque = -w.collider_wrench(end, (x_end, 0, 0))[1][0]
    gj = cable.gj
    span = x_end - seg
    s = w.stats()
    return {"angle": angle, "torque": torque, "theory_torque": gj * angle / span, "gj": gj,
            "yielded": s["beams_deformed"], "torn": s["beams_broken"]}


def _clamp_root(cable: Cable, w: core.World) -> int:
    if cable.sections < 3 or w.node_count != cable.sections * cable.section:
        raise ValueError("the uniform cantilever needs at least two bays and no plug")
    clamp = w.add_collider(core.SHAPE_BOX, (0.002, 0.002, 0.002))
    w.set_collider_state(clamp, (0, 0, 0), (1, 0, 0, 0), (0, 0, 0), (0, 0, 0))
    for k in (0, 1):
        w.attach(f"s{k}_*", clamp)
    return clamp


def cantilever_sag(cable: Cable, seconds: float = 2.5) -> tuple[float, float]:
    """Tip drop under uniform self-weight and Euler-Bernoulli's w L^4 / 8 EI."""
    w = cable.world(gravity=(0.0, 0.0, -9.81))
    clamp = _clamp_root(cable, w)
    initial = cable.centreline(w)
    free = initial[-1, 0] - initial[1, 0]  # measured from the last fixed section
    for _ in range(int(seconds / 0.01)):
        w.set_collider_state(clamp, (0, 0, 0), (1, 0, 0, 0), (0, 0, 0), (0, 0, 0))
        w.advance(0.01)
        if not np.isfinite(w.positions()).all():
            raise FloatingPointError("nonfinite cantilever position")
    sag = float(initial[-1, 2] - cable.centreline(w)[-1, 2])
    weight_per_m = w.total_mass * 9.81 / cable.length
    return sag, float(weight_per_m * free ** 4 / (8 * cable.ei))


def axial_reaction(cable: Cable, displacement: float) -> float:
    """Stretch the free span over 0.2 s, hold until 0.75 s and average the last 0.25 s."""
    w = cable.world()
    clamp = _clamp_root(cable, w)
    end = w.add_collider(core.SHAPE_BOX, (0.002, 0.002, 0.002))
    w.set_collider_state(end, (cable.length, 0, 0), (1, 0, 0, 0), (0, 0, 0), (0, 0, 0))
    w.attach(f"s{cable.sections - 1}_*", end)
    forces = []
    for tick in range(75):
        x = cable.length + displacement * min(1.0, tick / 20)
        speed = displacement / 0.2 if tick < 20 else 0.0
        w.set_collider_state(clamp, (0, 0, 0), (1, 0, 0, 0), (0, 0, 0), (0, 0, 0))
        w.set_collider_state(end, (x, 0, 0), (1, 0, 0, 0), (speed, 0, 0), (0, 0, 0))
        w.advance(0.01)
        if tick >= 50:
            forces.append(-w.collider_wrench(end, (x, 0, 0))[0][0])
    return float(np.mean(forces))


if __name__ == "__main__":
    cable = Cable()
    t = twist_test(cable)
    print(f"twist {t['angle']} rad: torque {t['torque']:.5f} N m (St-Venant {t['theory_torque']:.5f}, "
          f"GJ {t['gj']:.4g} N m^2)", flush=True)
    for radius in [float(a) for a in sys.argv[1:]] or [0.3, 0.12, 0.08, 0.05]:
        r = bend_test(cable, radius)

        def as_radius(k):
            return "none" if not k == k or abs(k) < 1e-3 else f"{1000 / abs(k):.0f} mm"
        print(f"R {1000 * radius:.0f} mm: peak moment {r['peak_moment']:.4f} N m (theory {r['theory_peak_moment']:.4f}); "
              f"set radius {as_radius(r['set_curvature'])} (theory {as_radius(r['theory_set_curvature'])}); "
              f"yielded {r['yielded']}, torn {r['torn']}", flush=True)
