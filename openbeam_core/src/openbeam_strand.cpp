// SPDX-License-Identifier: GPL-3.0-or-later
#include "openbeam_strand.h"
#include "Strand.h"

#include <memory>
#include <vector>

namespace S = RoR::Strand;

static_assert(S::MIN_NODES == 2 && S::MAX_NODES == 4096 && S::MAX_ATTACHMENTS == 8,
    "Strand.h limits do not match the optional C API");

struct ob_strand
{
    S::Chain chain;
    std::vector<S::Vec3> x, v, prediction, next_x, next_v;
    double drag;
};

namespace {

void Store(double* out, const S::Vec3& v)
{
    out[0] = v.x;
    out[1] = v.y;
    out[2] = v.z;
}

// In units of one bay, trapezoidal weights overestimate the second
// moment of the line by n/6. Moving d from each end to its neighbor
// removes 2(n-1)d, preserving total mass and centroid. Symmetry then
// gives exact integration through degree three. No clamp dependence.
double MassWeight(int i, int n, bool cubic)
{
    const double d = cubic && n > 1 ? n / (12.0 * (n - 1)) : 0.0;
    double weight = i == 0 || i == n ? 0.5 - d : 1.0;
    if (i == 1) weight += d;
    if (i == n - 1) weight += d;
    return weight;
}

} // namespace

ob_strand* ob_strand_create(const ob_strand_params* p)
try
{
    if (!p || p->segments < 1 || p->segments >= S::MAX_NODES ||
        (p->clamp_first & ~1) || (p->clamp_last & ~1) || (p->cubic_mass & ~1) ||
        !S::Finite(p->node_damping) || p->node_damping < 0 || p->node_damping * p->step >= 2)
        return nullptr;

    S::Params settings;
    settings.spacing = p->length / p->segments;
    settings.linear_density = p->linear_density;
    settings.axial_stiffness = p->ea;
    settings.bend_stiffness = p->ei;
    settings.bend_damping = p->bend_damping;
    settings.clamp_first = p->clamp_first != 0;
    settings.clamp_last = p->clamp_last != 0;

    auto s = std::make_unique<ob_strand>();
    const int count = p->segments + 1;
    if (s->chain.Configure(count, settings, p->step) != S::Status::OK)
        return nullptr;
    s->drag = p->node_damping;
    s->x.resize(count);
    s->v.resize(count);
    s->prediction.resize(count);
    s->next_x.resize(count);
    s->next_v.resize(count);
    for (int i = 0; i < count; ++i)
    {
        const double mass = settings.linear_density * settings.spacing *
            MassWeight(i, p->segments, p->cubic_mass != 0);
        if (s->chain.SetNodeMass(i, mass) != S::Status::OK)
            return nullptr;
        s->x[i].x = i * settings.spacing;
    }
    return s.release();
}
catch (...)
{
    return nullptr;
}

void ob_strand_destroy(ob_strand* strand)
{
    delete strand;
}

int ob_strand_step(ob_strand* s, const double gravity[3],
    const ob_strand_pin* pins, int count, double* reactions)
try
{
    if (!s || !gravity || count < 0 || count > S::MAX_ATTACHMENTS || (count && !pins))
        return -1;
    const S::Vec3 g{gravity[0], gravity[1], gravity[2]};
    if (!S::Finite(g)) return -1;
    const int n = s->chain.Count();
    S::Attachment ties[S::MAX_ATTACHMENTS];
    S::AttachmentResult loads[S::MAX_ATTACHMENTS];
    auto pinned = [&](int node, int end) {
        for (int j = 0; j < end; ++j)
            if (ties[j].node == node) return true;
        return false;
    };
    for (int j = 0; j < count; ++j)
    {
        const int i = pins[j].node;
        const double* target = pins[j].target;
        ties[j].node = i;
        ties[j].point = {target[0], target[1], target[2]};
        if (i < 0 || i >= n || pinned(i, j) || !S::Finite(ties[j].point))
            return -1;
    }
    const auto& p = s->chain.GetParams();
    if ((p.clamp_first && !(pinned(0, count) && pinned(1, count))) ||
        (p.clamp_last && !(pinned(n - 2, count) && pinned(n - 1, count))))
        return -1;

    const double h = s->chain.StepSize();
    for (int i = 0; i < n; ++i)
        s->prediction[i] = s->x[i] + s->v[i] * ((1 - s->drag * h) * h) + g * (h * h);

    S::Chain::StepInput input;
    input.previous = s->x.data();
    input.predicted = s->prediction.data();
    input.attachments = ties;
    input.attachment_count = count;
    const auto result = s->chain.Step(input, s->next_x.data(), s->next_v.data(), loads);
    const auto& state = s->chain.LastReadout();
    if (!result.valid || result.status != S::Status::OK || !state.valid || state.frozen || !state.converged)
        return -2;
    for (int j = 0; j < count; ++j)
        if (!loads[j].valid || loads[j].slipped) return -2;
    for (int i = 0; i < n; ++i)
        if (!S::Finite(s->next_x[i]) || !S::Finite(s->next_v[i])) return -2;

    s->x.swap(s->next_x);
    s->v.swap(s->next_v);
    if (reactions)
        for (int j = 0; j < count; ++j) Store(reactions + 3 * j, loads[j].reaction);
    return 0;
}
catch (...)
{
    return -2;
}

int ob_strand_get_node(const ob_strand* s, int node,
    double position[3], double velocity[3], double* mass)
{
    if (!s || node < 0 || node >= s->chain.Count()) return -1;
    if (position) Store(position, s->x[node]);
    if (velocity) Store(velocity, s->v[node]);
    if (mass) *mass = s->chain.NodeMass(node);
    return 0;
}
