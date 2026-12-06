#include "utils.h"

#include <cmath>
#include <iostream>
#include <string>
#include <vector>

namespace
{
constexpr double kTolerance = 1e-10;

bool near(double actual, double expected, const std::string &label)
{
    if (std::abs(actual - expected) <= kTolerance)
        return true;
    std::cerr << label << ": expected " << expected << ", got " << actual << std::endl;
    return false;
}

arx::JointState make_state(double timestamp, double pos, double vel, double torque, double gripper_pos,
                           double gripper_vel = 0.0, double gripper_torque = 0.0)
{
    arx::JointState state{1};
    state.timestamp = timestamp;
    state.pos[0] = pos;
    state.vel[0] = vel;
    state.torque[0] = torque;
    state.gripper_pos = gripper_pos;
    state.gripper_vel = gripper_vel;
    state.gripper_torque = gripper_torque;
    return state;
}

bool test_constant_velocity_cubic()
{
    const std::vector<double> durations{1.0 / 30.0, 0.05, 0.1};
    const std::vector<double> samples{0.0, 0.25, 0.5, 0.75, 1.0};
    const double start_time = 1.0;
    const double start_pos = 0.2;
    const double velocity = 1.5;

    for (double duration : durations)
    {
        arx::JointStateInterpolator interpolator{1, "cubic"};
        interpolator.init(
            make_state(start_time, start_pos, velocity, 0.0, 0.01, 0.1, 1.0),
            make_state(start_time + duration, start_pos + velocity * duration, velocity, 2.0, 0.05, 0.3, 3.0));

        for (double sample : samples)
        {
            arx::JointState result = interpolator.interpolate(start_time + sample * duration);
            if (!near(result.pos[0], start_pos + velocity * sample * duration, "constant cubic position") ||
                !near(result.vel[0], velocity, "constant cubic velocity"))
                return false;
        }

        arx::JointState midpoint = interpolator.interpolate(start_time + 0.5 * duration);
        if (!near(midpoint.torque[0], 1.0, "cubic torque remains linear") ||
            !near(midpoint.gripper_pos, 0.03, "cubic gripper position remains linear") ||
            !near(midpoint.gripper_vel, 0.2, "cubic gripper velocity remains linear") ||
            !near(midpoint.gripper_torque, 2.0, "cubic gripper torque remains linear"))
            return false;
    }
    return true;
}

bool test_zero_velocity_smoothstep_scales_with_duration()
{
    const std::vector<double> durations{1.0 / 30.0, 0.05, 0.1};
    const double start_time = 2.0;
    const double delta = 0.1;
    const double sample = 0.25;
    const double expected_position = delta * (3.0 * sample * sample - 2.0 * sample * sample * sample);

    for (double duration : durations)
    {
        arx::JointStateInterpolator interpolator{1, "cubic"};
        interpolator.init(
            make_state(start_time, 0.0, 0.0, 0.0, 0.0),
            make_state(start_time + duration, delta, 0.0, 0.0, 0.0));
        arx::JointState result = interpolator.interpolate(start_time + sample * duration);
        const double expected_velocity = delta * (6.0 * sample - 6.0 * sample * sample) / duration;
        if (!near(result.pos[0], expected_position, "smoothstep position") ||
            !near(result.vel[0], expected_velocity, "smoothstep velocity"))
            return false;

        arx::JointState midpoint = interpolator.interpolate(start_time + 0.5 * duration);
        if (!near(midpoint.vel[0], 1.5 * delta / duration, "smoothstep peak velocity"))
            return false;
    }
    return true;
}

bool test_linear_behavior_is_unchanged()
{
    const double start_time = 3.0;
    const double duration = 0.1;
    arx::JointStateInterpolator interpolator{1, "linear"};
    interpolator.init(
        make_state(start_time, 0.2, 0.4, 1.0, 0.01),
        make_state(start_time + duration, 0.6, 0.8, 3.0, 0.05));
    arx::JointState result = interpolator.interpolate(start_time + 0.5 * duration);
    return near(result.pos[0], 0.4, "linear position") && near(result.vel[0], 0.6, "linear velocity") &&
           near(result.torque[0], 2.0, "linear torque") && near(result.gripper_pos, 0.03, "linear gripper");
}
} // namespace

int main()
{
    if (!test_constant_velocity_cubic() || !test_zero_velocity_smoothstep_scales_with_duration() ||
        !test_linear_behavior_is_unchanged())
        return 1;
    std::cout << "JointStateInterpolator tests passed" << std::endl;
    return 0;
}
