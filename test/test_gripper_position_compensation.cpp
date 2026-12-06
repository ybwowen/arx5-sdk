#include "app/gripper_position_compensation.h"

#include <cassert>
#include <cmath>
#include <stdexcept>

namespace
{

void assert_near(double actual, double expected, double tolerance = 1e-9)
{
    assert(std::abs(actual - expected) <= tolerance);
}

template <typename Exception, typename Callable> void assert_throws(Callable callable)
{
    bool threw = false;
    try
    {
        callable();
    }
    catch (const Exception &)
    {
        threw = true;
    }
    assert(threw);
}

} // namespace

int main()
{
    constexpr double closed = -0.037957;
    constexpr double open = 5.052834;
    constexpr double tolerance = 0.05;
    constexpr double width = 0.088;

    const auto closed_before = arx::compensate_gripper_position(-6.321241, closed, open, tolerance);
    const auto closed_after = arx::compensate_gripper_position(-0.037957, closed, open, tolerance);
    assert(closed_before.turns == 1);
    assert(closed_after.turns == 0);
    assert_near(closed_before.position_rad, -0.038055692820414, 1e-12);
    assert_near(closed_after.position_rad, closed, 1e-12);

    const auto middle = arx::compensate_gripper_position(2.506104, closed, open, tolerance);
    assert(middle.turns == 0);
    assert_near(middle.opening_ratio, 0.499737859990717, 1e-12);

    const auto open_before = arx::compensate_gripper_position(5.052834, closed, open, tolerance);
    const auto open_after = arx::compensate_gripper_position(-1.230068, closed, open, tolerance);
    assert(open_before.turns == 0);
    assert(open_after.turns == 1);
    assert_near(open_after.position_rad, 5.053117307179586, 1e-12);

    const auto reverse = arx::compensate_gripper_position(-1.230068, open, closed, tolerance);
    assert_near(reverse.opening_ratio, -0.000055650915464, 1e-12);

    const double open_motor_command =
        arx::gripper_width_to_motor_position(width, width, closed, open, open_after.turns);
    assert_near(open_motor_command, -1.230351307179586, 1e-12);
    const auto command_feedback = arx::compensate_gripper_position(open_motor_command, closed, open, tolerance);
    assert_near(command_feedback.opening_ratio, 1.0, 1e-12);

    const auto lower_tolerance = arx::compensate_gripper_position(closed - tolerance, closed, open, tolerance);
    assert_near(lower_tolerance.opening_ratio, -tolerance / (open - closed), 1e-12);

    // Once startup selected the branch, ordinary endpoint overshoot must not
    // be mistaken for a lost 2*pi branch. The existing SDK width safety check
    // remains responsible for deciding whether the resulting width is safe.
    const auto runtime_overshoot =
        arx::apply_gripper_position_branch(-0.0902185, closed, open, closed_after.turns);
    assert_near(runtime_overshoot.position_rad, -0.0902185, 1e-12);
    assert_near(runtime_overshoot.opening_ratio, -0.010265889917696483, 1e-12);

    assert_throws<std::runtime_error>([&]() {
        arx::compensate_gripper_position(5.5, closed, open, tolerance);
    });
    assert_throws<std::invalid_argument>([]() {
        arx::validate_gripper_limits(0.0, 6.2, 0.05);
    });
    assert_throws<std::invalid_argument>([]() {
        arx::validate_gripper_limits(1.0, 1.0, 0.05);
    });

    return 0;
}
