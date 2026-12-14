// SPDX-License-Identifier: GPL-3.0-or-later
// Exercise only the installed C API. Keep checks active in Release builds.
#include "openbeam_strand.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <memory>

namespace {

using Strand = std::unique_ptr<ob_strand, decltype(&ob_strand_destroy)>;
const double gravity[] = {0, 0, -9.81};
const double zero[] = {0, 0, 0};

#define CHECK(condition) do { if (!(condition)) { \
    std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #condition); return false; \
} } while (false)

ob_strand_params Params(int n, double length)
{
    return {n, length, .043, 1600, .002, .005, 6., .0005, 1, 0, 1};
}

bool TestInput()
{
    CHECK(!ob_strand_create(nullptr));
    auto bad = Params(0, .1);
    CHECK(!ob_strand_create(&bad));
    bad = Params(1, .1); // clamp requires two segments
    CHECK(!ob_strand_create(&bad));
    bad = Params(12, .15);
    bad.ea = std::numeric_limits<double>::quiet_NaN();
    CHECK(!ob_strand_create(&bad));
    const auto p = Params(12, .15);
    Strand s(ob_strand_create(&p), ob_strand_destroy);
    CHECK(s && ob_strand_get_node(s.get(), 13, nullptr, nullptr, nullptr) == -1);
    ob_strand_pin pins[] = {{0, {}}, {1, {p.length / p.segments}}, {1, {}}};
    double reactions[9] = {123.};
    CHECK(ob_strand_step(s.get(), gravity, pins, 1, reactions) == -1); // incomplete clamp
    CHECK(ob_strand_step(s.get(), gravity, pins, 3, reactions) == -1); // duplicate
    pins[2].node = 12;
    pins[2].target[0] = std::numeric_limits<double>::infinity();
    CHECK(ob_strand_step(s.get(), gravity, pins, 3, reactions) == -1);
    double tip[3];
    CHECK(ob_strand_get_node(s.get(), 12, tip, nullptr, nullptr) == 0);
    CHECK(tip[2] == 0 && reactions[0] == 123.);
    return true;
}

bool TestMassAndRelease()
{
    for (int n : {1, 2, 11, 24})
    {
        auto p = Params(n, .15);
        p.clamp_first = 0;
        Strand s(ob_strand_create(&p), ob_strand_destroy);
        CHECK(s);
        double moment[4] = {};
        for (int i = 0; i <= n; ++i)
        {
            double x[3], m;
            CHECK(ob_strand_get_node(s.get(), i, x, nullptr, &m) == 0 && m > 0.);
            for (int j = 0; j < 4; ++j) moment[j] += m * std::pow(x[0] / p.length, j);
        }
        for (int j = 0; j < (n == 1 ? 2 : 4); ++j)
            CHECK(std::abs(moment[j] - p.linear_density * p.length / (j + 1)) < 1.e-14);
        const ob_strand_pin pin = {0, {}};
        CHECK(ob_strand_step(s.get(), zero, &pin, 1, nullptr) == 0);
        CHECK(ob_strand_step(s.get(), gravity, nullptr, 0, nullptr) == 0);
        double v[3];
        CHECK(ob_strand_get_node(s.get(), 0, nullptr, v, nullptr) == 0);
        CHECK(std::abs(v[2] - gravity[2] * p.step) < 1.e-10);
    }
    return true;
}

bool TestSag(int n, double length)
{
    const auto p = Params(n, length);
    Strand s(ob_strand_create(&p), ob_strand_destroy);
    CHECK(s);
    const ob_strand_pin pins[] = {{0, {}}, {1, {length / n}}};
    double reactions[6];
    for (int k = 0; k < 5000; ++k)
        CHECK(ob_strand_step(s.get(), gravity, pins, 2, reactions) == 0);
    double tip[3];
    CHECK(ob_strand_get_node(s.get(), n, tip, nullptr, nullptr) == 0);
    const double w = p.linear_density * -gravity[2];
    const double reference = w * std::pow(length - length/n, 4) / (8 * p.ei);
    std::printf("segments=%d length=%.12g sag=%.12g linear=%.12g\n", n, length, -tip[2], reference);
    CHECK(std::abs(-tip[2] / reference - 1.) < .007);
    CHECK(std::abs((reactions[2] + reactions[5]) / (w * length) + 1.) < .001);
    return true;
}

bool TestPull()
{
    auto p = Params(32, .16);
    p.cubic_mass = 0;
    Strand s(ob_strand_create(&p), ob_strand_destroy);
    CHECK(s);
    const double bay = p.length / p.segments;
    ob_strand_pin pins[] = {{0, {}}, {1, {bay}}, {p.segments, {p.length}}};
    double reactions[9], force = 0.;
    for (int k = 1; k <= 1500; ++k)
    {
        pins[2].target[0] = p.length + (p.length - bay) / p.ea * std::min(k / 400., 1.);
        CHECK(ob_strand_step(s.get(), zero, pins, 3, reactions) == 0);
        if (k > 1000) force -= reactions[6] / 500;
    }
    std::printf("axial reaction=%.12g N\n", force);
    CHECK(std::abs(force - 1.) < .001);
    return true;
}

} // namespace

int main()
{
    if (!TestInput() || !TestMassAndRelease() || !TestPull() || !TestSag(32, .16)) return 1;
    for (int n : {12, 24, 48})
        if (!TestSag(n, .15) || !TestSag(n, .15 * n / (n - 1))) return 1;
    return 0;
}
