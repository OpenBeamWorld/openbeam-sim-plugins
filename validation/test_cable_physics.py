# SPDX-License-Identifier: GPL-3.0-or-later
"""Physics validation of OpenBeam cables against theory (bending_rig.py describes the rig).

    python -m pytest validation -q

Each check compares the 3-D lattice with an independent model that shares only
the inputs: beam theory for the elastic response, a fibre-section model for
yield and the set left after unloading. The tolerances are what the lattice
achieves today, and the README reports the measured values.
"""

from __future__ import annotations

import json

import numpy as np
import pytest

from bending_rig import Cable, axial_reaction, bend_test, cantilever_sag, twist_test


@pytest.fixture(scope="module")
def cable():
    return Cable(length=0.2, segment=0.01)


def elastica_sag(span):
    """Inextensible heavy elastica, for the short elastic cantilevers here."""
    # Normalized arc coordinate u. Integrate theta'' = -q (1-u) cos(theta)
    # back from theta'(1)=0, then forward from theta(0)=0. The fixed point
    # converges for these modest loads. Use nominal inputs independently
    # of the lattice, including the density and undeformed length.
    u = np.linspace(0, 1, 1025)
    q = 0.043 * 9.81 * span**3 / 0.002

    def integral(f):
        return np.r_[0, np.cumsum((f[1:] + f[:-1]) * (0.5 / (len(u) - 1)))]

    angle = np.zeros_like(u)
    for _ in range(40):
        curvature = integral((q * (1 - u) * np.cos(angle))[::-1])[::-1]
        new = integral(curvature)
        if np.max(np.abs(new - angle)) < 1e-12:
            return span * integral(np.sin(new))[-1]
        angle = new
    raise AssertionError("elastica reference did not converge")


@pytest.mark.parametrize("segments,length", [(12, 0.15), (24, 0.15), (48, 0.15), (32, 0.16),
                                              (12, None), (24, None), (48, None)])
def test_cantilever_sag_matches_euler_bernoulli(segments, length):
    """One bay lies inside the clamp. None holds the free span fixed at 150 mm."""
    if length is None:
        length = 0.15 * segments / (segments - 1)
    spacing = length / segments
    span = length - spacing
    cable = Cable(length=length, segment=spacing)
    sag, theory = cantilever_sag(cable)
    assert theory == pytest.approx(0.043 * 9.81 * span**4 / (8 * 0.002), rel=1e-5)
    assert sag == pytest.approx(theory, rel=0.007)
    assert sag == pytest.approx(elastica_sag(span), rel=0.007)


def test_coarse_axial_reaction():
    """The rigid grips suppress ring contraction at both ends of the braced span."""
    cable = Cable(length=0.15, segment=0.15 / 12)
    displacement = (cable.length - cable.segment) / cable.ea
    assert axial_reaction(cable, displacement) == pytest.approx(1.0, rel=0.00066)


def test_axial_reaction():
    """EA = 1600 N over 155 mm of free cable should give 1 N at 96.875 micrometres."""
    cable = Cable(length=0.16, segment=0.005)
    assert axial_reaction(cable, 0.155 / 1600) == pytest.approx(1.0, rel=0.005)


@pytest.mark.parametrize("n,segments,length,ea,ei", [
    (4, 24, 0.075, 1250, 0.0024), (5, 24, 0.075, 1250, 0.0024), (8, 24, 0.075, 1250, 0.0024),
    (4, 12, 0.15, 1600, 0.002), (4, 15, 0.18, 1900, 0.0017),
])
def test_small_strain_rigidities(n, segments, length, ea, ei):
    """Virtual pull, end couple and transverse tip load on the serialized truss."""
    cable = Cable(length=length, segment=length / segments, section=n, extra=("--ea", str(ea), "--ei", str(ei)))
    w = cable.world()
    x = w.positions()
    springs = []
    beams = json.loads(cable.jbeam.read_text())["cable"]["beams"][1:]
    for row in beams:
        if isinstance(row, dict):
            k = row["beamSpring"]
        else:
            springs.append(k)
    # Linearize the elastic energy of each bar along its rest direction.
    # Neither load excites roll in a straight regular prism.
    stiffness = np.zeros((x.size, x.size))
    for index, ((a, b), k) in enumerate(zip(w.beam_nodes, springs, strict=True)):
        dx = x[b] - x[a]
        length = np.linalg.norm(dx)
        if index < (cable.sections - 1) * n:
            k = cable.area * cable.e_long / length
        dofs = np.r_[3*a:3*a+3, 3*b:3*b+3]
        gradient = np.r_[-dx, dx] / length
        stiffness[np.ix_(dofs, dofs)] += k * np.outer(gradient, gradient)
    free = stiffness[6*n:, 6*n:]  # fix the first two sections
    loads = np.zeros((len(free), 3))
    z = x[-n:, 2] - x[-n:, 2].mean()
    loads[-3*n::3, 0] = 1 / n
    loads[-3*n::3, 1] = z / (z @ z)
    loads[-3*n+2::3, 2] = 1 / n
    extension, rotation, transverse = np.diag(loads.T @ np.linalg.solve(free, loads))
    span = x[-1, 0] - x[n, 0]
    # Independently impose unit axial displacement on the entire last ring.
    # Both grips prevent transverse motion, unlike the point-force check above.
    if n % 2 == 0 and ["s0_0", f"s1_{n // 2}"] in beams:
        end = np.zeros(3 * n)
        end[::3] = 1
        interior = free[:-3*n, :-3*n]
        motion = np.r_[np.linalg.solve(interior, -free[:-3*n, -3*n:] @ end), end]
        assert span * (motion @ free @ motion) == pytest.approx(ea, rel=1e-5)
    # Allow for end effects where the clamp prevents section relaxation.
    assert span / extension == pytest.approx(ea, rel=0.003)
    assert span / rotation == pytest.approx(ei, rel=0.003)
    assert transverse == pytest.approx(span**3 / (3 * ei), rel=0.01)


@pytest.mark.parametrize("bracing", ["auto", "off"])
def test_endpoint_masses_and_step(bracing):
    """The 24-bay octagonal cable used to diverge in the first 10 ms with half end masses."""
    cable = Cable(length=0.15, segment=0.00625, section=8, extra=("--shear-bracing", bracing))
    masses = []
    for row in json.loads(cable.jbeam.read_text())["cable"]["nodes"][1:]:
        if isinstance(row, dict):
            mass = row["nodeWeight"]
        else:
            masses.append(mass)
    expected = 0.043 * 0.00625 / 8
    assert masses == pytest.approx([expected / 2] * 8 + [expected] * (23 * 8) + [expected / 2] * 8)
    w = cable.world()
    assert w.step == cable.max_step
    assert w.total_mass == pytest.approx(0.15 * 0.043)
    sag, _ = cantilever_sag(cable, seconds=0.1)
    assert 0 < sag < 0.03


def test_actual_spacing_height_and_ei():
    cable = Cable(length=0.15, segment=0.013, extra=("--height", "0.1", "--ei", "0.004"))
    sag, theory = cantilever_sag(cable, seconds=0)
    assert sag == 0
    assert theory == pytest.approx(0.043 * 9.81 * (0.15 - 0.15 / 12)**4 / (8 * 0.004))


def test_step_accounts_for_plug_boot_twist_and_damping():
    def generate(*options):
        return Cable(length=0.2, segment=0.02, extra=options)

    plain = generate()
    plug = generate("--rj45", "--boot-length", "0")
    boot = generate("--rj45")
    assert boot.world().total_mass == pytest.approx(0.043 * 0.2 + 0.008)
    assert boot.max_step < plug.max_step < plain.max_step
    assert generate("--gj", "0.01").max_step < plain.max_step
    assert generate("--damping-ratio", "0.1").max_step < plain.max_step


def test_bending_stiffness_and_no_set_below_yield(cable):
    """Bent more gently than the yield radius, the moment is EI kappa and the cable springs back straight."""
    r = bend_test(cable, 0.3, increments=40)
    assert r["peak_moment"] == pytest.approx(r["theory_peak_moment"], rel=0.007)
    assert r["peak_moment"] == pytest.approx(cable.ei / 0.3, rel=0.007)
    assert r["yielded"] == 0 and r["torn"] == 0
    assert abs(r["set_curvature"]) <= 0.01


def test_permanent_set_matches_fibre_theory(cable):
    """Bent past yield, the conductors yield, and the set left after unloading matches the fibre-section
    model: the cable remembers the bend."""
    r = bend_test(cable, 0.07, increments=80)
    assert r["yielded"] > 0 and r["torn"] == 0
    assert r["peak_moment"] == pytest.approx(r["theory_peak_moment"], rel=0.02)
    assert r["set_curvature"] == pytest.approx(r["theory_set_curvature"], rel=0.007)
    assert 1.0 / abs(r["set_curvature"]) > 0.07       # it springs part of the way back


def test_torsion_matches_st_venant(cable):
    """Twisted between its grips, the cable resists with GJ angle / length: the lattice's own diagonals
    and its twist elements together give the cable's torsional stiffness, and it stays elastic. (The
    elements are sized from GJ, so this checks the implementation, not GJ itself.)"""
    r = twist_test(cable, 0.5)
    assert r["torque"] == pytest.approx(r["theory_torque"], rel=0.001)
    assert r["yielded"] == 0 and r["torn"] == 0
