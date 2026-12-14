/* SPDX-License-Identifier: GPL-3.0-or-later */
#ifndef OPENBEAM_STRAND_H_
#define OPENBEAM_STRAND_H_

#include "openbeam_core.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Optional elastic centerline API in openbeam_core (OPENBEAM_ENABLE_STRAND).
 * Independent of ob_world. No JBeam, contacts, twist, plasticity or breaking.
 * SI units. Distinct handles are independent. Use one thread per handle. */
typedef struct ob_strand ob_strand;

typedef struct ob_strand_params
{
    int segments;           /* 1..4095, nodes numbered 0..segments */
    double length;          /* m, uniform spacing >= 0.0001 m */
    double linear_density;  /* kg/m, positive */
    double ea;              /* axial rigidity, N, positive */
    double ei;              /* bending rigidity, N m^2, nonnegative */
    double bend_damping;    /* Kelvin-Voigt time, s, nonnegative */
    double node_damping;    /* drag rate, 1/s, 0 <= rate * step < 2 */
    double step;            /* fixed time step, s, positive */
    int clamp_first;        /* 1 weights the root bending row for pins 0,1 */
    int clamp_last;         /* 1 for pins segments-1,segments */
    int cubic_mass;         /* 0 half endpoints, 1 cubic mass quadrature */
} ob_strand_params;

typedef struct ob_strand_pin
{
    int node;
    double target[3];       /* prescribed xyz at the END of this step, m */
} ob_strand_pin;

/* Initially at rest from (0,0,0) along +X. Returns NULL on invalid parameters
 * or allocation failure. Flags must be 0 or 1. Clamps need >= 2 segments. */
OB_API ob_strand* ob_strand_create(const ob_strand_params* params);
OB_API void ob_strand_destroy(ob_strand* strand);

/* One fixed step. Pass 0..8 distinct pins, including both nodes of each
 * configured clamp, every step. Omit a non-clamp pin to release it. Use NULL
 * pins only for count zero. Gravity is xyz acceleration in m/s^2.
 * Optional reactions_xyz receives 3*count doubles in pin order, forces in N
 * exerted by the strand on the pins during this step.
 * Returns 0 on success, -1 for invalid input, -2 for solver failure.
 * On failure the node readback and caller's output buffer are unchanged. */
OB_API int ob_strand_step(ob_strand* strand, const double gravity[3],
    const ob_strand_pin* pins, int count, double* reactions_xyz);

/* Read one node. Each output is optional. Returns 0 or -1 for an invalid
 * handle or index. */
OB_API int ob_strand_get_node(const ob_strand* strand, int node,
    double position[3], double velocity[3], double* mass);

#ifdef __cplusplus
}
#endif
#endif
