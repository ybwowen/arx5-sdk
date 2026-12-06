#ifndef COMMON_H
#define COMMON_H

#include <Eigen/Core>
#include <Eigen/Dense>
#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace arx
{
using Pose6d = Eigen::Matrix<double, 6, 1>;
using VecDoF = Eigen::VectorXd; // mutable size according to the robot motor number
enum class MotorType
{
    EC_A4310,
    DM_J4310,
    DM_J4340,
    DM_J8009,
    NONE, // If any motor is disabled (e.g. gripper motor)
};

struct JointState
{
    double timestamp = 0.0f;
    VecDoF pos;
    VecDoF vel;
    VecDoF torque;
    double gripper_pos = 0.0f;    // m; 0 for close, GRIPPER_WIDTH for fully open
    double gripper_vel = 0.0f;    // s^{-1}; currently not supported
    double gripper_torque = 0.0f; // Nm; currently not supported
    JointState(int dof) : pos(VecDoF::Zero(dof)), vel(VecDoF::Zero(dof)), torque(VecDoF::Zero(dof))
    {
    }
    JointState(VecDoF pos, VecDoF vel, VecDoF torque, double gripper_pos)
        : pos(pos), vel(vel), torque(torque), gripper_pos(gripper_pos)
    {
    }
    JointState(VecDoF pos, VecDoF vel, VecDoF torque, double gripper_pos, double gripper_vel, double gripper_torque)
        : pos(pos), vel(vel), torque(torque), gripper_pos(gripper_pos), gripper_vel(gripper_vel),
          gripper_torque(gripper_torque)
    {
    }

    JointState operator+(const JointState &other) const
    {
        return JointState(pos + other.pos, vel + other.vel, torque + other.torque, gripper_pos + other.gripper_pos,
                          gripper_vel + other.gripper_vel, gripper_torque + other.gripper_torque);
    }
    JointState operator-(const JointState &other) const
    {
        return JointState(pos - other.pos, vel - other.vel, torque - other.torque, gripper_pos - other.gripper_pos,
                          gripper_vel - other.gripper_vel, gripper_torque - other.gripper_torque);
    }
    JointState operator*(const double &scalar) const
    {
        return JointState(pos * scalar, vel * scalar, torque * scalar, gripper_pos * scalar, gripper_vel * scalar,
                          gripper_torque * scalar);
    }
    JointState operator/(const double &scalar) const
    {
        return JointState(pos / scalar, vel / scalar, torque / scalar, gripper_pos / scalar, gripper_vel / scalar,
                          gripper_torque / scalar);
    }
    // For pybind11 to update values
    VecDoF &get_pos_ref()
    {
        return pos;
    }
    VecDoF &get_vel_ref()
    {
        return vel;
    }
    VecDoF &get_torque_ref()
    {
        return torque;
    }
};

// Coulomb friction feedforward per joint: c_i * tanh(v_i / v_t). The rig's friction is flat from 0.05 to 0.8 rad/s
// (sysid 2026-11-24), so there is no viscous term; tanh fades it out below v_t so a resting joint gets no push.
inline void validate_coulomb_friction(const VecDoF &coulomb, double transition_velocity, int joint_dof)
{
    if (coulomb.size() != joint_dof || !coulomb.allFinite() || (coulomb.array() < 0.0).any())
        throw std::invalid_argument("friction_coulomb must hold one finite non-negative value (N*m) per joint");
    if (!std::isfinite(transition_velocity) || transition_velocity <= 0.0)
        throw std::invalid_argument("friction_transition_velocity must be finite and positive (rad/s)");
}

inline VecDoF coulomb_friction_torque(const VecDoF &velocity, const VecDoF &coulomb, double transition_velocity)
{
    return coulomb.cwiseProduct((velocity / transition_velocity).array().tanh().matrix());
}

// DM motor velocity units: the SDK packs DM velocity over +-DM_V_MAX (45 rad/s) while a motor may unpack over its own
// VMAX (30 rad/s on the X5's DM_J4310 joints, measured 11-26). velocity_feedback_scale = motor VMAX / DM_V_MAX:
// read joint velocity = readout * scale, sent DM velocity = joint velocity / scale. EC motors are not rescaled on send.
// (Same mechanism as the vendored flash-aloha SDK.)
// A non-finite velocity is sent as 0 (no velocity drive): this runs in the 500 Hz send loop, where an exception would
// terminate the process mid-cycle. The scale itself is checked once, when the controller is built.
inline double motor_protocol_velocity_command(MotorType motor_type, double joint_velocity, double velocity_feedback_scale)
{
    if (!std::isfinite(joint_velocity))
        return 0.0;
    if (motor_type == MotorType::DM_J4310 || motor_type == MotorType::DM_J4340 || motor_type == MotorType::DM_J8009)
        return joint_velocity / velocity_feedback_scale;
    return joint_velocity;
}

inline double joint_velocity_from_motor(double motor_velocity_readout, double velocity_feedback_scale)
{
    return motor_velocity_readout * velocity_feedback_scale;
}

// Gripper (a DM motor): width velocity (m/s) <-> motor velocity, motor_span = motor readout from closed to open
// (gripper_open_readout, or the signed gripper_limits_override span).
inline double gripper_motor_velocity_command(double gripper_velocity, double gripper_width, double motor_span,
                                             double velocity_feedback_scale)
{
    if (!std::isfinite(gripper_velocity))
        return 0.0;
    return gripper_velocity / gripper_width * motor_span / velocity_feedback_scale;
}

inline double gripper_velocity_from_motor(double motor_velocity_readout, double gripper_width, double motor_span,
                                          double velocity_feedback_scale)
{
    return motor_velocity_readout * velocity_feedback_scale / motor_span * gripper_width;
}

// Gripper stall guard (the upstream direction fix). Above gripper_torque_max / 2 the SDK keeps the previous gripper
// command when the new one moves further INTO the measured torque: a squeeze freezes closing, jaws pushed open freeze
// opening. The motor torque reading is signed in motor angle, so the guard needs the motor's open direction: the
// sign of (open - closed) of gripper_limits_override when it is set, else of gripper_open_readout. The old test
// assumed the angle grows when opening and, on a reversed calibration, froze OPENING during a squeeze.
inline double gripper_open_direction(const std::vector<double> &limits_override, double open_readout)
{
    if (limits_override.size() == 2)
        return limits_override[1] - limits_override[0] >= 0.0 ? 1.0 : -1.0;
    return open_readout >= 0.0 ? 1.0 : -1.0;
}

// True when a gripper command change delta_pos (m; positive opens) must be held back under torque gripper_torque.
inline bool gripper_cmd_blocked(double gripper_torque, double open_direction, double delta_pos)
{
    const double blocked = gripper_torque * open_direction > 0.0 ? 1.0 : -1.0; // 1: opening blocked, -1: closing
    return delta_pos * blocked > 0.0;
}

// What one control cycle used and sent: the feedback the torque terms were computed from, the gravity and friction
// terms, and the per-joint gains / targets / torques given to the motors (after clipping).
struct ControlCycleTelemetry
{
    std::uint64_t sequence = 0;
    double timestamp = 0.0; // controller time (s) when the cycle computed its command
    VecDoF control_joint_position;
    VecDoF control_joint_velocity;
    VecDoF gravity_torque;
    VecDoF friction_torque;
    VecDoF final_motor_kp;
    VecDoF final_motor_kd;
    VecDoF final_joint_position_command;
    VecDoF final_joint_velocity_command;
    VecDoF final_joint_torque_command;
    explicit ControlCycleTelemetry(int dof)
        : control_joint_position(VecDoF::Zero(dof)), control_joint_velocity(VecDoF::Zero(dof)),
          gravity_torque(VecDoF::Zero(dof)), friction_torque(VecDoF::Zero(dof)), final_motor_kp(VecDoF::Zero(dof)),
          final_motor_kd(VecDoF::Zero(dof)), final_joint_position_command(VecDoF::Zero(dof)),
          final_joint_velocity_command(VecDoF::Zero(dof)), final_joint_torque_command(VecDoF::Zero(dof))
    {
    }
};

struct Gain
{
    VecDoF kp;
    VecDoF kd;
    float gripper_kp = 0.0f;
    float gripper_kd = 0.0f;
    Gain(int dof) : kp(VecDoF::Zero(dof)), kd(VecDoF::Zero(dof))
    {
    }
    Gain(VecDoF kp, VecDoF kd, float gripper_kp, float gripper_kd)
        : kp(kp), kd(kd), gripper_kp(gripper_kp), gripper_kd(gripper_kd)
    {
        if (kp.size() != kd.size())
            throw std::invalid_argument("Length of kp is not equal to kd.");
    }
    Gain operator+(const Gain &other) const
    {
        return Gain(kp + other.kp, kd + other.kd, gripper_kp + other.gripper_kp, gripper_kd + other.gripper_kd);
    }
    Gain operator*(const double &scalar) const
    {
        return Gain(kp * scalar, kd * scalar, gripper_kp * scalar, gripper_kd * scalar);
    }
    VecDoF &get_kp_ref()
    {
        return kp;
    }
    VecDoF &get_kd_ref()
    {
        return kd;
    }
};

struct EEFState
{
    double timestamp = 0.0f;
    Pose6d pose_6d;               // x, y, z, roll, pitch, yaw
    double gripper_pos = 0.0f;    // m; 0 for close, GRIPPER_WIDTH for fully open
    double gripper_vel = 0.0f;    // s^{-1}
    double gripper_torque = 0.0f; // Nm
    EEFState() : pose_6d(Pose6d::Zero())
    {
    }
    EEFState(Pose6d pose_6d, double gripper_pos) : pose_6d(pose_6d), gripper_pos(gripper_pos)
    {
    }
    EEFState(Pose6d pose_6d, double gripper_pos, double gripper_vel, double gripper_torque)
        : pose_6d(pose_6d), gripper_pos(gripper_pos), gripper_vel(gripper_vel), gripper_torque(gripper_torque)
    {
    }
    EEFState operator+(const EEFState &other) const
    {
        return EEFState(pose_6d + other.pose_6d, gripper_pos + other.gripper_pos, gripper_vel + other.gripper_vel,
                        gripper_torque + other.gripper_torque);
    }
    EEFState operator*(const double &scalar) const
    {
        return EEFState(pose_6d * scalar, gripper_pos * scalar, gripper_vel * scalar, gripper_torque * scalar);
    }
    Pose6d &get_pose_6d_ref()
    {
        return pose_6d;
    }
};

} // namespace arx

#define sleep_ms(x) std::this_thread::sleep_for(std::chrono::milliseconds(x))
#define sleep_us(x) std::this_thread::sleep_for(std::chrono::microseconds(x))
#define get_time_us()                                                                                                  \
    std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now().time_since_epoch()).count()

#endif
