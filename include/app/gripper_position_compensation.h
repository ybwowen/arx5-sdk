#ifndef GRIPPER_POSITION_COMPENSATION_H
#define GRIPPER_POSITION_COMPENSATION_H

#include <algorithm>
#include <cmath>
#include <sstream>
#include <stdexcept>

namespace arx
{

constexpr double GRIPPER_TWO_PI = 6.28318530717958647692;

struct GripperPositionCompensation
{
    double position_rad;
    int turns;
    double opening_ratio;
};

inline void validate_gripper_limits(double closed_rad, double open_rad, double tolerance_rad)
{
    if (!std::isfinite(closed_rad) || !std::isfinite(open_rad) || !std::isfinite(tolerance_rad))
        throw std::invalid_argument("gripper limits and tolerance must be finite");
    if (closed_rad == open_rad)
        throw std::invalid_argument("gripper closed/open limits must be different");
    if (tolerance_rad < 0.0)
        throw std::invalid_argument("gripper limits tolerance must not be negative");
    if (std::abs(open_rad - closed_rad) + 2.0 * tolerance_rad >= GRIPPER_TWO_PI)
        throw std::invalid_argument("gripper travel plus twice the tolerance must be smaller than 2*pi");
}

inline GripperPositionCompensation apply_gripper_position_branch(double measured_rad, double closed_rad,
                                                                  double open_rad, int turns)
{
    if (!std::isfinite(measured_rad) || !std::isfinite(closed_rad) || !std::isfinite(open_rad))
        throw std::invalid_argument("gripper position and limits must be finite");
    if (closed_rad == open_rad)
        throw std::invalid_argument("gripper closed/open limits must be different");

    const double position_rad = measured_rad + GRIPPER_TWO_PI * turns;
    return GripperPositionCompensation{
        position_rad,
        turns,
        (position_rad - closed_rad) / (open_rad - closed_rad),
    };
}

inline GripperPositionCompensation compensate_gripper_position(double measured_rad, double closed_rad,
                                                                double open_rad, double tolerance_rad)
{
    validate_gripper_limits(closed_rad, open_rad, tolerance_rad);
    if (!std::isfinite(measured_rad))
        throw std::invalid_argument("measured gripper position must be finite");

    const double lower = std::min(closed_rad, open_rad);
    const double upper = std::max(closed_rad, open_rad);
    const double midpoint = (lower + upper) / 2.0;
    const int nearest_turn = static_cast<int>(std::round((midpoint - measured_rad) / GRIPPER_TWO_PI));

    int candidate_count = 0;
    double selected_position = 0.0;
    int selected_turn = 0;
    for (int turns = nearest_turn - 1; turns <= nearest_turn + 1; ++turns)
    {
        const double candidate = measured_rad + GRIPPER_TWO_PI * turns;
        if (candidate >= lower - tolerance_rad && candidate <= upper + tolerance_rad)
        {
            ++candidate_count;
            selected_position = candidate;
            selected_turn = turns;
        }
    }

    if (candidate_count != 1)
    {
        std::ostringstream message;
        message << "expected one compensated gripper position in [" << lower << ", " << upper
                << "] rad, got " << candidate_count << " for measured " << measured_rad << " rad";
        throw std::runtime_error(message.str());
    }

    return apply_gripper_position_branch(measured_rad, closed_rad, open_rad, selected_turn);
}

inline double gripper_width_to_motor_position(double width_m, double gripper_width_m, double closed_rad,
                                              double open_rad, int feedback_turns)
{
    if (!std::isfinite(width_m) || !std::isfinite(gripper_width_m) || gripper_width_m <= 0.0)
        throw std::invalid_argument("gripper command and physical width must be finite, with width positive");
    const double canonical_position = closed_rad + width_m / gripper_width_m * (open_rad - closed_rad);
    return canonical_position - GRIPPER_TWO_PI * feedback_turns;
}

} // namespace arx

#endif // GRIPPER_POSITION_COMPENSATION_H
