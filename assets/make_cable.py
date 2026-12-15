#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Writes a JBeam cable, and its beam materials, from physical properties.

Geometry. A cable is a prism lattice: N nodes per cross-section (default
4), spaced `segment` apart along x, on a circle of radius r_lattice.
Longitudinal beams carry tension and bending; ring beams (sides and braces)
hold each section's shape; two helices of diagonal beams resist shear and
torsion. (In a straight chain of single nodes, skip beams give no bending
stiffness to first order.) The script solves for k_long and r_lattice from
the small-strain EA and EI of a repeating bay, including inclined diagonals
and deformation of the braced rings. On even rings with excessive shear
compliance the generator also connects opposing nodes across the bay.
For uniform cables with these diameter braces the axial sizing accounts
for two rigid grips, with one bay inside the root clamp.
Use --shear-bracing on or off to hold the topology fixed across lengths.
N = 4 or more keeps the
cross-section symmetric about both bending axes; with N = 3 a fibre that has
yielded tilts the section's stiff axes, and in-plane bending then drags the
cable out of plane, exaggerating its permanent set.

Material. A cable is a composite: copper conductors that yield and a polymer
jacket that mostly springs back. The longitudinal beams are the conductors:
they get the engine's calibrated elastoplastic damage law with physical
parameters (written to <out>.materials, loaded with ob_world_load_materials or
the plugins' `materials` option). The diagonal and ring beams are the jacket
and stay elastic: they spread a bend along the cable instead of letting it fold
at one plastic hinge, and spring part of the conductors' set back, as a real
cable does. Bending to radius R strains a fibre at r_lattice by r/R:
  yield radius     bent tighter, the conductors yield and the cable keeps a
                   permanent set (coil memory)
  damage strain    accumulated plastic strain at which the conductors' ductility
                   starts to run out (copper: about 0.3, a kink rather than a
                   handling bend)
  break strain     accumulated plastic strain at which a conductor tears (copper
                   elongates 30 to 45 % before it breaks)
The rated minimum bend radius (TIA-568: four diameters for Cat6) is a
performance limit, not a mechanical one: it is written to the .materials
header for hosts to check the cable's shape against, and is not a damage
threshold. The engine's damage criterion accumulates plastic strain, so
damage onset is set from copper's ductility rather than from one bend: a cable
swinging in a gripper yields back and forth slightly and must not exhaust it.


What is physical and what is not:
  - mass per metre, diameter, bending stiffness and min bend radius are cable
    data (defaults: Cat6, from the sources in the README);
  - the damage and break strains are copper's ductility (handbook values);
  - the yield radius is an estimate until measured (README: calibration);
  - the torsional stiffness GJ defaults to an isotropic rod's, EI / (1 + nu)
    with nu = 0.4; published cables range from about 0.16 EI to 2.5 EI. A
    lattice of axial beams has almost none of its own (its diagonals lie
    nearly along the axis), so the .materials file adds twist elements for
    the rest: without them a tightly bent bay rolls over instead of bending
    its conductors, and the cable never takes the set it should;
  - EA is an effective value: copper cables are nearly inextensible, which an
    explicit integrator follows only with a tiny step. The defaults stretch
    about 0.06 % under 1 N. The printed step is a conservative bound for the
    straight lattice with up to 6/s of node drag. Check contact and large
    deformations separately. One fibre strain sets both the yield radius and the
    pull at which the conductors yield in tension, EA r / R_yield, so a
    reduced EA also lowers that pull: about 20 N with the defaults, where a
    real Cat6's copper yields near its 110 N rated pulling tension. A cable
    held at both ends must be given slack before it is moved, as one would in
    practice; to study pulling itself, raise EA (about 51 kN makes the two
    agree for Cat6) and run at the smaller step it prints.

  python make_cable.py --out my_cable.jbeam --rj45          # Cat6 with an RJ45 plug
  python make_cable.py --out lc_fibre.jbeam --diameter 0.002 --mass-per-metre 0.0095 \\
      --ei 0.0001 --ea 800 --min-bend-radius 0.0075 --yield-radius 0.05
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

# An RJ45 plug with its boot: 30 x 12 x 14 mm, 8 g (plug about 2 g, boot and strain relief the rest).
RJ45_SIZE = (0.030, 0.012, 0.014)
RJ45_MASS = 0.008
NODE_DAMPING = 6.0  # /s, as in the validation rig
# An opposite pair of nodes can also be joined across the bay. Give each
# such brace twice the axial rigidity of a conductor in the periodic design.
CROSS_EA_RATIO = 2.0
# Scale the rings with the sum of nominal member rigidities across a
# bay: one conductor, two half-rigidity helices and the optional brace.
BRACED_RING_RATIO = (2 + CROSS_EA_RATIO) / 2


def bay_rigidities(s: float, n: int, r: float, cross: bool = False) -> tuple[float, float]:
    """Periodic EA and EI per unit longitudinal spring, for the fully braced regular ring."""
    a = math.pi / n
    b = 2 * r * math.sin(a)
    d = math.hypot(s, b)
    q, p = s / d, b / d
    c = 0.5 * q
    ring_ratio = BRACED_RING_RATIO if cross else 1.0

    def diagonal(j):
        # Rigid sections give c*q^2 (project elongation and force). Opposite
        # diagonals cancel axial warping. In the section plane, extension drives
        # radial dilation (harmonic j=1), bending the second harmonic (j=2).
        # The sum of squared chord extensions over all braces and sides is
        # n/(4 sin^2(j*a)) times the sum over sides. Minimise the energy
        # 2c(q*u + p*v)^2 + ring_ratio*(s/b) n/(4 sin^2(j*a)) v^2 over side extension v
        # for prescribed axial displacement u at the diagonal midpoint.
        return c * q**2 / (1 + 4 * p**3 * math.sin(j * a)**2 / (n * ring_ratio))

    if cross:
        # With a unit axial strain and radial dilation v, the two diagonal
        # families share the same relaxed ring. Their normalized energies
        # are x*(1+B*v)^2 and y*(1+D*v)^2. All the ring chords together
        # contribute ring_ratio*n*r^2/(s*b)*v^2. Eliminate v by minimization.
        B, D = (b / s)**2, (2 * r / s)**2
        x, y = q**3, CROSS_EA_RATIO / (1 + D)**1.5
        relief = (x * B + y * D)**2 / (x * B**2 + y * D**2 + ring_ratio * n * r**2 / (s * b))
        ea = n * s * (1 + x + y - relief)
    else:
        ea = n * s * (1 + 2 * diagonal(1))
    # A diameter brace has zero midpoint offset. The second harmonic
    # displaces its opposite ends equally, so it adds no linear EI or GJ.
    ei = n * s * r**2 * (0.5 + diagonal(2) * math.cos(a)**2)
    return ea, ei


def size_bay(s: float, n: int, ea: float, ei: float, cross: bool = False) -> tuple[float, float]:
    """Match EI/EA by radius, then scale all springs together to match EA."""
    # Per unit spring EI >= n*s*r^2/2 and EA <= n*s*(2 + cross ratio).
    lo, hi = 0.0, math.sqrt(2 * (2 + (CROSS_EA_RATIO if cross else 0)) * ei / ea)
    for _ in range(48):
        r = (lo + hi) / 2
        axial, bending = bay_rigidities(s, n, r, cross)
        if bending / axial < ei / ea:
            lo = r
        else:
            hi = r
    return r, ea / axial


def size_gripped_bay(s: float, n: int, ea: float, ei: float, span: int,
                     radius: float, spring: float) -> tuple[float, float, float]:
    """Correct a diameter-braced periodic design for a finite pull between rigid rings.

    Match EA over the free span in bays. Preserve periodic EI and the transverse
    stiffness under unit shear. A diameter brace has no first-order bending arm,
    so its stiffness can be set from shear once EI fixes the conductor spring.
    """
    side = 2 * math.sin(math.pi / n)
    B, D = (side * radius / s)**2, (2 * radius / s)**2
    # Transverse projection of both helices and one diameter brace per node,
    # omitting the common factor n*s/2 for an isotropic section.
    shear = spring * (B / (1 + B)**1.5 + CROSS_EA_RATIO * D / (1 + D)**1.5)

    def trial(r):
        k = ei / bay_rigidities(s, n, r, cross=True)[1]
        B, D = (side * r / s)**2, (2 * r / s)**2
        x = (1 + B)**-1.5
        y = (shear / k - x * B) / D
        # As in bay_rigidities, x and y are the axial projections. With
        # strain e and mean dilation v of the two rings, normalized bay
        # energy is A*e^2 + 2*C*e*v + H*v^2, plus R*v_i^2 per ring.
        A, C, H = 1 + x + y, x * B + y * D, x * B**2 + y * D**2
        R = BRACED_RING_RATIO * n * r / (s * side)
        # At constant force F = A*e + C*v, the free rings satisfy
        # R*v_i + G/4*(v_{i-1} + 2*v_i + v_{i+1}) = -C*F/A.
        # The grips have zero dilation. Sum the two decaying geometric
        # sequences to get mean dilation relative to the periodic solution.
        G = H - C**2 / A
        rho = -G / (2 * R + G + 2 * math.sqrt(R * (R + G)))
        w = rho**span
        fraction = 1 - (1 + rho) / (1 - rho) * (1 - w) / (1 + w) / span
        axial = n * s * k / (1 / A + (C / A)**2 * fraction / (R + G))
        return axial, k, y * (1 + D)**1.5

    # Removing end contraction stiffens the span. Increase the radius to
    # recover compliance at fixed EI. Keep the periodic design if the
    # specified shear leaves no positive, bracketed solution.
    lo, hi = radius, 2 * radius
    if trial(hi)[0] > ea:
        return radius, spring, CROSS_EA_RATIO
    for _ in range(48):
        r = (lo + hi) / 2
        axial, k, ratio = trial(r)
        if axial > ea:
            lo = r
        else:
            hi = r
    if ratio <= 0:
        return radius, spring, CROSS_EA_RATIO
    return r, k, ratio


def build(args) -> tuple[str, str, dict]:
    length, segment = args.length, args.segment
    sections = max(2, round(length / segment) + 1)
    s = length / (sections - 1)
    n = args.section
    r, k_long = size_bay(s, n, args.ea, args.ei)
    # Estimate the shear part of the transverse tip-force compliance:
    # (L/GA)/(L^3/3EI), with one bay in the clamp. Project a unit shear
    # onto both helices. Add diameter braces only on shear-soft meshes
    # where the larger calibrated section still fits inside the jacket.
    side = 2 * r * math.sin(math.pi / n)
    d = math.hypot(s, side)
    ga = n * s * (0.5 * s / d * k_long) * (side / d)**2
    shear_ratio = 3 * args.ei / (ga * max(s, length - s)**2)
    cross = False
    cross_ratio = CROSS_EA_RATIO
    if args.shear_bracing == "on" or (args.shear_bracing == "auto" and n % 2 == 0 and shear_ratio > 0.01):
        radius, spring = size_bay(s, n, args.ea, args.ei, cross=True)
        if not args.rj45 and sections > 2:
            radius, spring, cross_ratio = size_gripped_bay(
                s, n, args.ea, args.ei, sections - 2, radius, spring)
        if args.shear_bracing == "on" or 2 * radius <= args.diameter:
            r, k_long, cross = radius, spring, True
    ring = 2.0 * r * math.sin(math.pi / n)
    diag = math.hypot(s, ring)
    node_mass = args.mass_per_metre * s / n               # each bay contributes half to either end
    ring_ratio = BRACED_RING_RATIO if cross else 1.0
    k_ring = ring_ratio * k_long * s / ring
    k_diag = 0.5 * s / diag * k_long

    def damp(k: float, m: float) -> float:               # a fraction of critical, per beam
        return 2.0 * args.damping_ratio * math.sqrt(k * m)

    def nid(i: int, j: int) -> str:
        return f"s{i}_{j}"

    nodes, beams_long, beams_diag, beams_ring = [], [], [], []
    for i in range(sections):
        for j in range(n):
            a = math.pi / 2.0 + (j + 0.5 * (n % 2 == 0)) * 2.0 * math.pi / n
            nodes.append((nid(i, j), i * s, r * math.cos(a), args.height + r * math.sin(a)))
            # sides, and braces across the section so it keeps its shape
            for step in range(1, n // 2 + 1):
                if step < n / 2 or j < n // 2:
                    beams_ring.append((nid(i, j), nid(i, (j + step) % n)))
            if i + 1 < sections:
                beams_long.append((nid(i, j), nid(i + 1, j)))
                beams_diag.append((nid(i, j), nid(i + 1, (j + 1) % n)))
                beams_diag.append((nid(i, j), nid(i + 1, (j - 1) % n)))

    plug_nodes, plug_beams, k_plug, plug_mass = [], [], 0.0, 0.0
    if args.rj45:
        lx, ly, lz = RJ45_SIZE
        plug_mass = RJ45_MASS / 8
        for k in range(8):                                # back face (x = length) first, then front
            x = length + (lx if k & 4 else 0.0)
            y = (ly / 2) * (1 if k & 1 else -1)
            z = args.height + (lz / 2) * (1 if k & 2 else -1)
            plug_nodes.append((f"rj_{k}", x, y, z))
        ids = [n for n, *_ in plug_nodes]
        plug_beams = [(ids[a], ids[b]) for a in range(8) for b in range(a + 1, 8)]
        last = [nid(sections - 1, j) for j in range(n)]
        before = [nid(sections - 2, j) for j in range(n)]
        plug_beams += [(n, ids[k]) for n in last for k in range(4)]       # the end section into the back face
        plug_beams += [(n, ids[k]) for n in before for k in range(4)]     # and the strain relief behind it
        # Rigid next to the cable: stiff, yet stable at the step the cable needs.
        k_plug = 0.15 * plug_mass * (2.0 / (1.5 * 60e-6)) ** 2 / 7

    # A shared station carries two half-bays, an end station just one.
    masses = {}
    for i in range(sections):
        m = node_mass * (0.5 if i in (0, sections - 1) else 1.0)
        for j in range(n):
            masses[nid(i, j)] = m
    for name, *_ in plug_nodes:
        masses[name] = plug_mass

    lines = ["{", f'"{args.name}": {{',
             f'    "information": {{"name": "OpenBeam cable {args.name}", "authors": "OpenBeam"}},',
             '    "slotType": "main",',
             '    "nodes": [',
             '        ["id", "posX", "posY", "posZ"],']
    for entries, friction in ((nodes, 0.8), (plug_nodes, 0.5)):
        last_mass = None
        for name, x, y, z in entries:
            if masses[name] != last_mass:
                last_mass = masses[name]
                lines.append(f'        {{"nodeWeight": {last_mass:.9g}, "frictionCoef": {friction}}},')
            lines.append(f'        ["{name}", {x:.9g}, {y:.9g}, {z:.9g}],')
    lines[-1] = lines[-1].rstrip(",")
    # Beam order matters: the .materials file addresses beams by index.
    lines += ["    ],", '    "beams": [', '        ["id1:", "id2:"],']
    springs = dict.fromkeys(masses, 0.0)
    dashpots = dict.fromkeys(masses, 0.0)
    previous = None

    def beam(a, b, k):
        nonlocal previous
        # Twice the reduced mass preserves the original equal-mass damping.
        ma, mb = masses[a], masses[b]
        damping = damp(k, 2 * ma * mb / (ma + mb))
        for key in (a, b):
            springs[key] += k
            dashpots[key] += damping
        if previous != (k, damping):
            limits = ', "beamDeform": "FLT_MAX", "beamStrength": "FLT_MAX"' if previous is None else ""
            lines.append(f'        {{"beamSpring": {k:.9g}, "beamDamp": {damping:.9g}{limits}}},')
            previous = k, damping
        lines.append(f'        ["{a}", "{b}"],')

    # Taper the jacket without changing the conductors. With diagonal and
    # ring multipliers f and g, the jacket's bending compliance relative to
    # the bare jacket is (1/f + h/g)/(1+h), from bay_rigidities above.
    fibre_ei = 0.5 * n * k_long * s * r**2
    h = 4 * (ring / diag)**3 * math.sin(2 * math.pi / n)**2 / (n * ring_ratio)

    def boot_factors(i: int) -> tuple[float, float]:
        d = length - (i + 0.5) * s
        if not plug_nodes or args.boot_length <= 0 or d >= args.boot_length:
            return 1.0, 1.0
        extra_ei = args.ei * (args.boot_ei - 1) * (1 - d / args.boot_length)
        extra = extra_ei / (args.ei - fibre_ei)
        # Keep the ring unchanged unless it would account for over half
        # the target compliance. Then split compliance equally, avoiding
        # a singular or negative diagonal stiffness on short bays.
        if 1 - extra * h >= (1 + h) / 2:
            return (1 + extra) / (1 - extra * h), 1.0
        f = 2 * (1 + extra) / (1 + h)
        return f, h * f

    factors = [boot_factors(i) for i in range(sections - 1)]
    for a, b in beams_long:
        beam(a, b, k_long)
    for index, (a, b) in enumerate(beams_diag):
        beam(a, b, k_diag * factors[index // (2 * n)][0])
    if cross:
        k_cross = cross_ratio * k_long * s / math.hypot(s, 2 * r)
        for i in range(sections - 1):
            for j in range(n):
                beam(nid(i, j), nid(i + 1, (j + n // 2) % n), k_cross)
    braces = n * (n - 1) // 2
    for index, (a, b) in enumerate(beams_ring):
        i = index // braces
        # A shared ring receives half the jacket contribution from either bay.
        left, right = factors[max(0, i - 1)][1], factors[min(i, sections - 2)][1]
        beam(a, b, k_ring * (left + right) / 2)
    for a, b in plug_beams:
        beam(a, b, k_plug)
    lines[-1] = lines[-1].rstrip(",")
    lines += ["    ]", "}", "}", ""]

    # Physical fibre material. Each fibre stands for 1/N of the cable's section.
    area = math.pi * (args.diameter / 2.0) ** 2 / n
    eps_y = r / args.yield_radius                         # strain where permanent set begins
    hardening_fraction = args.hardening

    def plastic_at(radius: float) -> float:               # fibre plastic strain when bent to radius
        total = r / radius
        return max(0.0, (total - eps_y) / (1.0 + hardening_fraction))

    onset, at_break = args.damage_strain, args.break_strain

    def material(k: float, beam_length: float) -> tuple:
        e = k * beam_length / area
        sigma_y = e * eps_y
        h = e * hardening_fraction
        # Damage-driver work from onset to the break radius (stress times plastic strain).
        capacity = (sigma_y + h * 0.5 * (onset + at_break)) * max(at_break - onset, 1e-9)
        return area, e, sigma_y, h, onset, capacity

    n_long, n_diag = len(beams_long), len(beams_diag) + (len(beams_long) if cross else 0)
    mat_long = material(k_long, s)
    fmt = "{} {} {:.6g} {:.6g} {:.6g} {:.6g} {:.6g} {:.6g}"
    materials = "\n".join([
        f"# Beam materials for {args.out.name} (make_cable.py): first count area_m2 E_pa yield_pa",
        "#   hardening_pa damage_onset_plastic_strain damage_capacity_j_per_m3",
        f"# yield radius {args.yield_radius} m, damage strain {args.damage_strain}, "
        f"break strain {args.break_strain}, lattice radius {r:.6g} m",
        f"# rated min bend radius {args.min_bend_radius} m (a shape limit for hosts to check)",
        "# longitudinal fibres: the conductors",
        fmt.format(0, n_long, *mat_long),
        "# the diagonal and ring beams (the jacket) and any plug stay elastic",
        "",
    ])
    # Torsion: what the lattice's diagonals give (each changes length r^2 sin(2 pi / n) / diag per radian of
    # roll between sections), and twist elements for the rest of the cable's GJ.
    gj = args.gj if args.gj is not None else args.ei / 1.4
    gj_lattice = 2 * n * k_diag * (r * r * math.sin(2 * math.pi / n) / diag) ** 2 * s
    gj_twist = max(0.0, gj - gj_lattice)
    materials += (f"# twist elements: GJ {gj:.4g} N m^2 for the cable, {gj_lattice:.3g} from the lattice's diagonals\n"
                  f"twist 0 {n} {sections} {gj_twist:.6g} {args.damping_ratio:.6g}\n")
    # Bound twist in the same nodal units. For a straight regular section,
    # roll^2 <= sum(|displacement|^2)/(n*r^2). The core uses reduced polar
    # inertia for each twist damper, including bays next to an endpoint.
    arm = n * r**2
    for i in range(sections - 1):
        ia, ib = (masses[nid(j, 0)] * arm for j in (i, i + 1))
        k = gj_twist / s
        damping = damp(k, ia * ib / (ia + ib))
        for station in (i, i + 1):
            for j in range(n):
                springs[nid(station, j)] += k / arm
                dashpots[nid(station, j)] += damping / arm

    # For linear kick-drift require h^2 K + 2h C < 4M. Bound each squared
    # relative displacement by twice the sum at its ends. With incident
    # totals k,d this gives k*h^2 + 2*(d + node_drag*m/2)*h < 2m per node.
    # Leave 10% headroom and respect the core's upper limit. Never round up
    # to the core's minimum if the mesh would require a smaller step.
    max_step = 0.0005
    for name, mass in masses.items():
        d = dashpots[name] + NODE_DAMPING * mass / 2
        limit = 2 * mass / (math.sqrt(d * d + 2 * mass * springs[name]) + d)
        max_step = min(max_step, 0.9 * limit)
    yield_pull = args.ea * eps_y
    info = {"sections": sections, "axial_yield_pull_n": yield_pull, "per_section": n, "nodes": len(nodes) + len(plug_nodes),
            "beams": n_long + n_diag + len(beams_ring) + len(plug_beams), "lattice_radius_m": r,
            "length_m": length, "segment_m": s, "ea_n": args.ea, "ei_n_m2": args.ei,
            "shear_braced": cross, "unbraced_tip_shear_ratio": shear_ratio,
            "diagonal_spring_n_m": k_diag, "node_damping_per_s": NODE_DAMPING,
            "node_mass_kg": node_mass, "end_node_mass_kg": node_mass / 2, "max_stable_step_s": max_step,
            "contact_radius_m": max(0.0, args.diameter / 2.0 - r), "gj_n_m2": gj, "gj_lattice_n_m2": gj_lattice}
    if cross:
        info["diameter_brace_ea_ratio"] = cross_ratio
    return "\n".join(lines), materials, info


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", type=Path, default=Path("my_cable.jbeam"), help="output path (default: my_cable.jbeam)")
    ap.add_argument("--name", default="cable", help="the JBeam part name")
    ap.add_argument("--length", type=float, default=1.0, help="m")
    ap.add_argument("--segment", type=float, default=0.025, help="m between cross-sections")
    ap.add_argument("--section", type=int, default=4, help="nodes per cross-section, 3 or more (default 4)")
    ap.add_argument("--shear-bracing", choices=("auto", "on", "off"), default="auto",
                    help="add across-bay diameter braces on even rings (auto above 1%% estimated tip shear)")
    ap.add_argument("--diameter", type=float, default=0.006, help="m (Cat6: 6 to 6.5 mm)")
    ap.add_argument("--mass-per-metre", type=float, default=0.043, help="kg/m (Cat6: about 0.043)")
    ap.add_argument("--ea", type=float, default=1600.0, help="effective axial stiffness, N")
    ap.add_argument("--ei", type=float, default=0.002, help="bending stiffness, N m^2 (Cat6: about 1e-3 to 1e-2)")
    ap.add_argument("--yield-radius", type=float, default=0.15,
                    help="m; bent tighter, the cable keeps a set (an estimate until measured)")
    ap.add_argument("--min-bend-radius", type=float, default=0.025,
                    help="m; the rated limit (Cat6: 4 x diameter, TIA-568), checked against the shape")
    ap.add_argument("--damage-strain", type=float, default=0.3,
                    help="accumulated plastic strain where the conductors' damage begins (copper: about 0.3)")
    ap.add_argument("--break-strain", type=float, default=0.45,
                    help="accumulated plastic strain where a conductor tears (copper: 0.3 to 0.45)")
    ap.add_argument("--hardening", type=float, default=0.05, help="post-yield slope as a fraction of E")
    ap.add_argument("--damping-ratio", type=float, default=0.05, help="fraction of critical damping per beam")
    ap.add_argument("--height", type=float, default=0.0, help="m; z of the cable's axis")
    ap.add_argument("--rj45", action="store_true", help="end the cable in an RJ45 plug (nodes rj_0 to rj_7)")
    ap.add_argument("--gj", type=float, help="torsional stiffness, N m^2 (default EI / 1.4, an isotropic rod's)")
    ap.add_argument("--boot-length", type=float, default=0.04,
                    help="m; the RJ45's strain-relief boot behind the plug (0: none)")
    ap.add_argument("--boot-ei", type=float, default=3.0,
                    help="the boot's bending stiffness at the plug as a multiple of the cable's, tapering to 1")
    ap.add_argument("--json", action="store_true", help="print generation data including the step in seconds")
    args = ap.parse_args()
    if any(isinstance(v, float) and not math.isfinite(v) for v in vars(args).values()):
        ap.error("all physical parameters must be finite")
    if args.section < 3 or min(args.length, args.segment, args.ea, args.ei, args.mass_per_metre) <= 0:
        ap.error("need at least 3 nodes per section and positive length, spacing, EA, EI and mass per metre")
    if args.shear_bracing == "on" and args.section % 2:
        ap.error("diameter braces need an even number of nodes per section")
    if args.damping_ratio < 0 or args.boot_ei < 1:
        ap.error("need nonnegative damping and a boot stiffness multiple of at least 1")
    if not args.min_bend_radius < args.yield_radius or not 0 < args.damage_strain < args.break_strain:
        ap.error("need min bend radius < yield radius and 0 < damage strain < break strain")
    text, materials, info = build(args)
    if info["max_stable_step_s"] < 1e-6:
        ap.error("step below the core minimum of 1 us: use longer segments, fewer section nodes or lower stiffness")
    args.out.write_bytes(text.encode("utf-8"))
    sidecar = args.out.with_suffix(".materials")
    sidecar.write_bytes(materials.encode("utf-8"))
    if args.json:
        print(json.dumps(info, allow_nan=False))
        return 0
    print(f"wrote {args.out} and {sidecar.name}: {info['nodes']} nodes, {info['beams']} beams; lattice radius "
          f"{1000 * info['lattice_radius_m']:.2f} mm, interior node mass {1000 * info['node_mass_kg']:.3f} g; "
          f"recommended step {info['max_stable_step_s']} s; "
          f"contact radius {1000 * info['contact_radius_m']:.2f} mm; GJ {info['gj_n_m2']:.3g} N m^2 "
          f"({info['gj_lattice_n_m2']:.2g} from the lattice); the conductors yield under an axial pull of "
          f"{info['axial_yield_pull_n']:.0f} N")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
