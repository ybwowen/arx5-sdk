// Coulomb friction feedforward: tau_i = c_i * tanh(v_i / v_t). Build: g++ -std=c++17 -I include -I<eigen> this.cpp
#include "app/common.h"
#include <cassert>
#include <cmath>
#include <cstdio>
#include <stdexcept>

using namespace arx;

static bool near(double a, double b) { return std::abs(a - b) < 1e-12; }

int main()
{
    VecDoF c(3);
    c << 0.3, 0.5, 0.1;
    VecDoF v(3);
    v << 0.0, 1.0, -1.0;
    VecDoF tau = coulomb_friction_torque(v, c, 0.02);
    assert(near(tau[0], 0.0));                       // at rest: no push
    assert(near(tau[1], 0.5 * std::tanh(50.0)));     // moving: full Coulomb level, same sign as v
    assert(near(tau[2], -0.1 * std::tanh(50.0)));
    VecDoF slow(3);
    slow << 0.002, 0.0, 0.0;
    assert(coulomb_friction_torque(slow, c, 0.02)[0] < 0.1 * 0.3 + 1e-12);   // below v_t it fades to zero

    bool threw = false;
    try { validate_coulomb_friction(c, 0.0, 3); } catch (const std::invalid_argument &) { threw = true; }
    assert(threw);                                   // v_t must be positive
    threw = false;
    VecDoF bad = c; bad[1] = -0.1;
    try { validate_coulomb_friction(bad, 0.02, 3); } catch (const std::invalid_argument &) { threw = true; }
    assert(threw);                                   // negative coefficient
    threw = false;
    try { validate_coulomb_friction(c, 0.02, 6); } catch (const std::invalid_argument &) { threw = true; }
    assert(threw);                                   // one coefficient per joint
    validate_coulomb_friction(c, 0.02, 3);           // valid: no throw
    std::puts("test_friction_compensation: ok");
    return 0;
}
