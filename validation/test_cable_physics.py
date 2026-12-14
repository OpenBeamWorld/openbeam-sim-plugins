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


def test_cantilever_sag_matches_euler_bernoulli():
    """Keep the original 12-bay geometry and tolerance for comparison."""
    sag, theory = cantilever_sag(Cable(length=0.15, segment=0.0125))
    assert sag == pytest.approx(theory, rel=0.1)


@pytest.mark.parametrize("segments,tolerance", [(12, 0.03), (24, 0.01), (48, 0.01)])
def test_refinement_at_fixed_free_span(segments, tolerance):
    """One bay lies inside the clamp. Allow more shear deflection for the coarsest mesh."""
    spacing = 0.15 / (segments - 1)
    cable = Cable(length=segments * spacing, segment=spacing)
    sag, theory = cantilever_sag(cable)
    assert theory == pytest.approx(0.043 * 9.81 * 0.15**4 / (8 * 0.002), rel=1e-5)
    assert sag == pytest.approx(theory, rel=tolerance)


def test_axial_reaction():
    """EA = 1600 N over 155 mm of free cable should give 1 N at 96.875 micrometres."""
    cable = Cable(length=0.16, segment=0.005)
    assert axial_reaction(cable, 0.155 / 1600) == pytest.approx(1.0, rel=0.005)


@pytest.mark.parametrize("n", [4, 5, 8])
def test_small_strain_rigidities(n):
    """Virtual unit pull and pure end couple on the serialized truss, independent of sag."""
    cable = Cable(length=0.075, segment=0.003125, section=n, extra=("--ea", "1250", "--ei", "0.0024"))
    w = cable.world()
    x = w.positions()
    springs = []
    for row in json.loads(cable.jbeam.read_text())["cable"]["beams"][1:]:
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
    loads = np.zeros((len(free), 2))
    z = x[-n:, 2] - x[-n:, 2].mean()
    loads[-3*n::3, 0] = 1 / n
    loads[-3*n::3, 1] = z / (z @ z)
    extension, rotation = np.diag(loads.T @ np.linalg.solve(free, loads))
    span = x[-1, 0] - x[n, 0]
    # Allow for end effects where the clamp prevents section relaxation.
    assert span / extension == pytest.approx(1250, rel=0.003)
    assert span / rotation == pytest.approx(0.0024, rel=0.003)


def test_endpoint_masses_and_step():
    """The 24-bay octagonal cable used to diverge in the first 10 ms with half end masses."""
    cable = Cable(length=0.15, segment=0.00625, section=8)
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
    assert r["peak_moment"] == pytest.approx(r["theory_peak_moment"], rel=0.05)
    assert r["yielded"] == 0 and r["torn"] == 0
    assert abs(r["set_curvature"]) <= 0.3            # a set radius of over 3 m: none


def test_permanent_set_matches_fibre_theory(cable):
    """Bent past yield, the conductors yield, and the set left after unloading matches the fibre-section
    model: the cable remembers the bend."""
    r = bend_test(cable, 0.07, increments=80)
    assert r["yielded"] > 0 and r["torn"] == 0
    assert r["peak_moment"] == pytest.approx(r["theory_peak_moment"], rel=0.05)
    assert r["set_curvature"] == pytest.approx(r["theory_set_curvature"], rel=0.08)
    assert 1.0 / abs(r["set_curvature"]) > 0.07       # it springs part of the way back


def test_torsion_matches_st_venant(cable):
    """Twisted between its grips, the cable resists with GJ angle / length: the lattice's own diagonals
    and its twist elements together give the cable's torsional stiffness, and it stays elastic. (The
    elements are sized from GJ, so this checks the implementation, not GJ itself.)"""
    r = twist_test(cable, 0.5)
    assert r["torque"] == pytest.approx(r["theory_torque"], rel=0.02)
    assert r["yielded"] == 0 and r["torn"] == 0
