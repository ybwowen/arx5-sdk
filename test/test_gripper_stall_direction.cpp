// Gripper stall guard direction (upstream fix): above gripper_torque_max/2 the SDK keeps the previous gripper
// command only when the new one moves further INTO the measured torque. A squeeze must freeze closing and
// let opening through, for reversed (open angle < closed angle) and normal calibrations alike.
// Build: g++ -std=c++17 -I include -I<eigen> this.cpp
#include "app/common.h"
#include <cassert>
#include <cstdio>
#include <vector>

using namespace arx;

int main()
{
    struct Calibration { const char *name; std::vector<double> limits; double open_readout; };
    const Calibration calibrations[] = {
        {"left 11-24 (reversed)", {-0.03, -3.386}, 5.03},
        {"right 11-03 (reversed)", {0.153162, -3.190852}, 5.03},
        {"normal, open_readout only", {}, 5.03},
        {"normal override", {0.0, 3.3}, 5.03},
    };
    for (const auto &c : calibrations)
    {
        const double open = gripper_open_direction(c.limits, c.open_readout);
        // A squeeze: the motor pushes toward closing, i.e. against the open direction.
        const double squeeze_torque = -0.9 * open;
        assert(gripper_cmd_blocked(squeeze_torque, open, -0.001));   // closing further is frozen
        assert(!gripper_cmd_blocked(squeeze_torque, open, +0.001));  // opening passes
        // Jaws pushed open by an outside force: opening further is frozen, closing passes.
        assert(gripper_cmd_blocked(-squeeze_torque, open, +0.001));
        assert(!gripper_cmd_blocked(-squeeze_torque, open, -0.001));
        std::printf("%s: open direction %+.0f ok\n", c.name, open);
    }
    assert(gripper_open_direction({-0.03, -3.386}, 5.03) < 0);
    assert(gripper_open_direction({}, -3.4) < 0);                    // a reversed open readout without override
    std::puts("test_gripper_stall_direction: ok");
    return 0;
}
