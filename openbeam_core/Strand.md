# Elastic centerline option

Use [openbeam_strand.h](include/openbeam_strand.h) for a uniform elastic
strand driven by gravity and prescribed point positions. It runs BOARS
`RoR::Strand::Chain` with its own handle. Keep using the JBeam `ob_world`
API for twist, permanent set, damage, plugs and contact with other bodies.
This option leaves the MuJoCo plugin and its cable demos unchanged.

## Build

The option defaults to off. Supply a local BOARS `source/main/physics`
directory containing `Strand.h`. The header is external to this repository.
For a core-only build, run these commands from the repository root with the
include path adjusted for your machine.

```sh
cmake -S . -B build-strand -DCMAKE_BUILD_TYPE=Release -DOPENBEAM_BUILD_MUJOCO_PLUGIN=OFF -DOPENBEAM_ENABLE_STRAND=ON -DOPENBEAM_STRAND_INCLUDE_DIR=/path/to/boars/source/main/physics
cmake --build build-strand --config Release
ctest --test-dir build-strand -C Release --output-on-failure
cmake --install build-strand --config Release --prefix build-strand/install
```

Link to `openbeam_core` from this build. Only an enabled build exports the
`ob_strand_*` symbols and installs the header.

## Cantilever example

This C example uses the same material and loading as the
[contract tests](tests/openbeam_strand_tests.cpp). The initial centerline
runs along +X from the origin. The first two pins form a clamp, so the free
span is the length minus one bay.

```c
#include "openbeam_strand.h"
#include <stdio.h>

int main(void)
{
    const ob_strand_params p = {
        12, .15, .043, 1600, .002, .005, 6., .0005, 1, 0, 1
    };
    ob_strand *s = ob_strand_create(&p);
    if (!s) return 1;
    const ob_strand_pin pins[] = {{0, {0, 0, 0}}, {1, {p.length / p.segments, 0, 0}}};
    const double g[] = {0, 0, -9.81};
    double f[6], tip[3];
    int rc = 0;
    for (int k = 0; k < 5000 && !rc; ++k)
        rc = ob_strand_step(s, g, pins, 2, f);
    if (!rc) rc = ob_strand_get_node(s, p.segments, tip, NULL, NULL);
    if (!rc) printf("drop %g m, vertical load on clamp %g N\n", -tip[2], f[2] + f[5]);
    ob_strand_destroy(s);
    return rc != 0;
}
```

Each call advances one fixed step. Supply end-of-step pin targets every
time. Move pins smoothly and keep each clamp pair one bay apart. For an
axial pull, add a pin at the tip and ramp its target along +X. The returned
reaction acts on the pin, so a tensile pull gives a negative X component.
The solver splits bending and stretch. The axial reaction can depend on
the step even after settling. Verify both motion and reaction at the chosen
step.

The last parameter, `cubic_mass`, selects a nodal quadrature rule. Zero
keeps half a bay of mass at each endpoint. For `n` bays with `n > 1`,
one transfers `n / (12 (n - 1))` of a bay's mass from each end to its
neighbor. That preserves total mass and centroid and integrates second
and third moments of the uniform line exactly. A single bay retains half
weights. This changes inertia as well as gravity loads.
