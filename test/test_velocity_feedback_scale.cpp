// DM motor velocity units (11-26): the SDK packs DM velocity over +-DM_V_MAX = 45 rad/s, the X5's DM_J4310 motors
// unpack over +-30, so a sent velocity reaches the motor x30/45 and a read one comes back x45/30 (11-26 replay logs:
// motor-torque regression v_cmd / q' = 0.63-0.65, SDK-read dq = 1.50 x d/dt q on J4-J6). The fix ported from the
// vendored (flash-aloha) SDK: joint_velocity_feedback_scale (read x scale, sent / scale on DM motors).
// Build: g++ -std=c++17 -I include -I<eigen> this.cpp src/utils.cpp
#include "app/common.h"
#include "app/config.h"
#include <cassert>
#include <cmath>
#include <cstdio>

using namespace arx;

static bool near(double a, double b) { return std::abs(a - b) < 1e-12; }

int main()
{
    const double s = 30.0 / 45.0;
    // sent: DM motors get v / scale, EC motors v unchanged
    assert(near(motor_protocol_velocity_command(MotorType::DM_J4310, 1.2, s), 1.2 / s));
    assert(near(motor_protocol_velocity_command(MotorType::EC_A4310, 1.2, s), 1.2));
    assert(near(motor_protocol_velocity_command(MotorType::DM_J4310, 1.2, 1.0), 1.2));
    // read: motor readout x scale
    assert(near(joint_velocity_from_motor(1.5, s), 1.0));
    // round trip on a DM joint: what the motor reads back for a sent velocity, as the joint velocity
    assert(near(joint_velocity_from_motor(motor_protocol_velocity_command(MotorType::DM_J4310, 0.7, s), s), 0.7));
    // a non-finite velocity is sent as 0 (no velocity drive) instead of throwing in the 500 Hz thread (Codex v5 #1)
    assert(near(motor_protocol_velocity_command(MotorType::DM_J4310, std::nan(""), s), 0.0));
    assert(near(motor_protocol_velocity_command(MotorType::EC_A4310, INFINITY, 1.0), 0.0));

    // gripper, both branches (span = gripper_open_readout, or the signed override span), one scale each way
    for (double span : {5.03, -3.356, 3.3})
    {
        const double w = 0.088, v = 0.05;
        const double motor = gripper_motor_velocity_command(v, w, span, s);
        assert(near(motor, v / w * span / s));
        assert(near(gripper_velocity_from_motor(motor, w, span, s), v));
    }

    assert(near(gripper_motor_velocity_command(std::nan(""), 0.088, 5.03, s), 0.0));   // Codex v5 round 2
    // config validation: one finite positive scale per joint; EC (and every non-DM) motor must stay 1 (Codex v5 #3)
    auto bad = RobotConfigFactory::get_instance().get_config("X5");
    assert(velocity_feedback_scales_error(bad).empty());
    bad.joint_velocity_feedback_scale[0] = 0.5;                       // EC joint 1
    assert(!velocity_feedback_scales_error(bad).empty());
    bad.joint_velocity_feedback_scale[0] = 1.0; bad.joint_velocity_feedback_scale[4] = 0.0;
    assert(!velocity_feedback_scales_error(bad).empty());
    bad.joint_velocity_feedback_scale = VecDoF::Ones(5);
    assert(!velocity_feedback_scales_error(bad).empty());
    bad = RobotConfigFactory::get_instance().get_config("X5"); bad.gripper_velocity_feedback_scale = std::nan("");
    assert(!velocity_feedback_scales_error(bad).empty());
    bad = RobotConfigFactory::get_instance().get_config("X5"); bad.motor_type.pop_back();   // shorter than joint_dof
    assert(!velocity_feedback_scales_error(bad).empty());

    // X5: EC joints 1, DM joints 30/45; the gripper (DM, not measured yet) stays 1
    auto x5 = RobotConfigFactory::get_instance().get_config("X5");
    for (int i = 0; i < 6; i++)
        assert(near(x5.joint_velocity_feedback_scale[i], x5.motor_type[i] == MotorType::DM_J4310 ? s : 1.0));
    assert(near(x5.gripper_velocity_feedback_scale, 1.0));
    // other models keep the old behaviour (scale 1)
    auto l5 = RobotConfigFactory::get_instance().get_config("L5");
    assert((l5.joint_velocity_feedback_scale.array() == 1.0).all());
    std::printf("velocity feedback scale: ok\n");
    return 0;
}
