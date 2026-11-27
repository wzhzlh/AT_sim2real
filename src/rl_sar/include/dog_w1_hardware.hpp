// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "rl_sdk.hpp"
#include "leg_driver/data_pack.h"
#include <array>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace dog_w1_hardware
{
// Policy: FR, FL, RR, RL; each hardware leg contains three joints and one wheel.
// Keep physical wiring independent of the policy/MJCF joint_mapping.
inline void ValidateMapping(const std::vector<int64_t>& legs)
{
    auto sorted = legs;
    std::sort(sorted.begin(), sorted.end());
    if (sorted != std::vector<int64_t>{0, 1, 2, 3})
        throw std::runtime_error("hardware_leg_order must be a permutation of [0,1,2,3] for policy FR,FL,RR,RL");
}
inline void Read(const std::array<LegState_t,4>& source, const std::vector<int64_t>& legs,
                 RobotState<float>& state)
{
    for (size_t leg = 0; leg < 4; ++leg) {
        for (size_t joint = 0; joint < 3; ++joint) {
            const auto& motor = source[legs[leg]].joint[joint];
            const auto i = 3*leg + joint;
            state.motor_state.q[i] = motor.rad;
            state.motor_state.dq[i] = motor.omega;
            state.motor_state.tau_est[i] = motor.torque;
        }
        state.motor_state.q[12+leg] = source[legs[leg]].wheel.rad;
        state.motor_state.dq[12+leg] = source[legs[leg]].wheel.omega;
        state.motor_state.tau_est[12+leg] = source[legs[leg]].wheel.torque;
    }
}
inline std::array<LegTarget_t,4> Write(const RobotCommand<float>& command,
    const std::vector<int64_t>& legs, float wheel_velocity_limit)
{
    std::array<LegTarget_t,4> target{};
    for (size_t leg = 0; leg < 4; ++leg) {
        for (size_t joint = 0; joint < 3; ++joint) {
            const auto i = 3*leg + joint;
            auto& motor = target[legs[leg]].joint[joint];
            motor.rad = command.motor_command.q[i];
            motor.omega = command.motor_command.dq[i];
            motor.torque = command.motor_command.tau[i];
            motor.kp = command.motor_command.kp[i];
            motor.kd = command.motor_command.kd[i];
            for (float value : {motor.rad, motor.omega, motor.torque, motor.kp, motor.kd})
                if (!std::isfinite(value)) throw std::runtime_error("Non-finite dog_w1 joint command");
            motor.torque = std::clamp(motor.torque, -23.5f, 23.5f);
        }
        auto& wheel = target[legs[leg]].wheel;
        wheel.rad = command.motor_command.q[12+leg];
        wheel.omega = command.motor_command.dq[12+leg];
        wheel.torque = command.motor_command.tau[12+leg];
        wheel.kp = command.motor_command.kp[12+leg];
        wheel.kd = command.motor_command.kd[12+leg];
        if (!std::isfinite(wheel.rad) || !std::isfinite(wheel.omega) ||
            !std::isfinite(wheel.torque) || !std::isfinite(wheel.kp) || !std::isfinite(wheel.kd))
            throw std::runtime_error("Non-finite dog_w1 wheel command");
        wheel.omega = std::clamp(wheel.omega, -wheel_velocity_limit, wheel_velocity_limit);
        wheel.torque = std::clamp(wheel.torque, -23.5f, 23.5f);
    }
    return target;
}
}
