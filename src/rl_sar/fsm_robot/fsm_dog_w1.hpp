// SPDX-License-Identifier: Apache-2.0
#ifndef DOG_W1_FSM_HPP
#define DOG_W1_FSM_HPP

#include "fsm.hpp"
#include "rl_sdk.hpp"

namespace dog_w1_fsm
{
class Passive : public RLFSMState
{
public:
    explicit Passive(RL* rl) : RLFSMState(*rl, "RLFSMStatePassive") {}
    void Enter() override { std::cout << LOGGER::NOTE << "dog_w1 passive. Press 0 to stand up." << std::endl; }
    void Run() override
    {
        auto kp = rl.params.Get<std::vector<float>>("passive_kp");
        auto kd = rl.params.Get<std::vector<float>>("passive_kd");
        for (int i = 0; i < rl.params.Get<int>("num_of_dofs"); ++i) {
            fsm_command->motor_command.kp[i] = kp[i];
            fsm_command->motor_command.kd[i] = kd[i];
            fsm_command->motor_command.dq[i] = 0.0f;
            fsm_command->motor_command.tau[i] = 0.0f;
        }
    }
    void Exit() override {}
    std::string CheckChange() override
    {
        if (rl.control.current_keyboard == Input::Keyboard::Num0 || rl.control.current_gamepad == Input::Gamepad::A)
            return "RLFSMStateGetUp";
        return state_name_;
    }
};

class GetUp : public RLFSMState
{
    float progress_pre_ = 0.0f;
    float progress_ = 0.0f;
    bool stand_from_check_ = false;
    static constexpr float pre_running_pos_[16] = {
        0.00f, -0.8f, 0.0f,
        0.00f,  0.8f, 0.0f,
        0.00f, -0.8f, 0.0f,
        0.00f,  0.8f, 0.0f,
        0.00f,  0.0f, 0.0f, 0.00f
    };
public:
    explicit GetUp(RL* rl) : RLFSMState(*rl, "RLFSMStateGetUp") {}
    void Enter() override
    {
        progress_pre_ = 0.0f;
        progress_ = 0.0f;
        stand_from_check_ = rl.fsm.previous_state_ &&
            rl.fsm.previous_state_->GetStateName() == "RLFSMStateCheck";
        rl.now_state = *fsm_state;
        if (!rl.fsm.previous_state_ || rl.fsm.previous_state_->GetStateName() == "RLFSMStatePassive")
            rl.start_state = *fsm_state;
    }
    void Run() override
    {
        std::vector<float> pre_target(pre_running_pos_, pre_running_pos_ + 16);
        auto stand_target = rl.params.Get<std::vector<float>>("default_dof_pos");
        if (stand_from_check_) {
            if (Interpolate(progress_pre_, rl.now_state.motor_state.q, pre_target, 3.0f, "dog_w1 pre-standing up", true)) return;
            if (Interpolate(progress_, pre_target, stand_target, 3.0f, "dog_w1 standing up", true)) return;
        } else {
            if (Interpolate(progress_pre_, rl.now_state.motor_state.q, pre_target, 1.0f, "dog_w1 pre-standing up", true)) return;
            if (Interpolate(progress_, pre_target, stand_target, 2.0f, "dog_w1 standing up", true)) return;
        }
    }
    void Exit() override {}
    std::string CheckChange() override
    {
        if (rl.control.current_keyboard == Input::Keyboard::P) return "RLFSMStatePassive";
        if (progress_ >= 1.0f) {
            if (rl.control.current_keyboard == Input::Keyboard::Num1 ||
                rl.control.current_gamepad == Input::Gamepad::RB_DPadUp) return "RLFSMStateRLLocomotion";
            if (rl.control.current_keyboard == Input::Keyboard::Num9) return "RLFSMStateGetDown";
            if (rl.control.current_keyboard == Input::Keyboard::Num7 ||
                rl.control.current_gamepad == Input::Gamepad::Y) return "RLFSMStateCheck";
        }
        return state_name_;
    }
};

class Check : public RLFSMState
{
    float progress_ = 0.0f;
    static constexpr float check_pos_[16] = {
        0.00f, -1.13f,  0.306f,
        0.00f,  1.13f, -0.306f,
        0.00f,  1.13f, -3.52f,
        0.00f, -1.13f,  3.52f,
        0.00f,  0.00f,  0.00f, 0.00f
    };
public:
    explicit Check(RL* rl) : RLFSMState(*rl, "RLFSMStateCheck") {}
    void Enter() override
    {
        progress_ = 0.0f;
        rl.now_state = *fsm_state;
        rl.start_state = rl.now_state;
        std::cout << LOGGER::NOTE << "dog_w1 check pose. Press 0 to stand up, 9 to get down." << std::endl;
    }
    void Run() override
    {
        std::vector<float> target(check_pos_, check_pos_ + 16);
        Interpolate(progress_, rl.now_state.motor_state.q, target, 5.0f, "dog_w1 check pose", true);
        auto kd = rl.params.Get<std::vector<float>>("check_kd");
        for (int i = 0; i < rl.params.Get<int>("num_of_dofs"); ++i)
            fsm_command->motor_command.kd[i] = kd[i];
    }
    void Exit() override {}
    std::string CheckChange() override
    {
        if (rl.control.current_keyboard == Input::Keyboard::P) return "RLFSMStatePassive";
        if (progress_ >= 1.0f) {
            if (rl.control.current_keyboard == Input::Keyboard::Num0 ||
                rl.control.current_gamepad == Input::Gamepad::A) return "RLFSMStateGetUp";
            if (rl.control.current_keyboard == Input::Keyboard::Num9 ||
                rl.control.current_gamepad == Input::Gamepad::B) return "RLFSMStateGetDown";
        }
        return state_name_;
    }
};

class GetDown : public RLFSMState
{
    float progress_ = 0.0f;
public:
    explicit GetDown(RL* rl) : RLFSMState(*rl, "RLFSMStateGetDown") {}
    void Enter() override { progress_ = 0.0f; rl.now_state = *fsm_state; }
    void Run() override
    {
        Interpolate(progress_, rl.now_state.motor_state.q, rl.start_state.motor_state.q,
                    2.0f, "dog_w1 getting down", true);
    }
    void Exit() override {}
    std::string CheckChange() override
    {
        if (progress_ >= 1.0f || rl.control.current_keyboard == Input::Keyboard::P) return "RLFSMStatePassive";
        if (rl.control.current_keyboard == Input::Keyboard::Num0) return "RLFSMStateGetUp";
        return state_name_;
    }
};

class Locomotion : public RLFSMState
{
    bool loaded_ = false;
public:
    explicit Locomotion(RL* rl) : RLFSMState(*rl, "RLFSMStateRLLocomotion") {}
    void Enter() override
    {
        loaded_ = false;
        rl.rl_init_done = false;
        rl.episode_length_buf = 0;
        rl.output_dof_pos_queue.clear();
        rl.output_dof_vel_queue.clear();
        rl.output_dof_tau_queue.clear();
        rl.config_name = "robot_lab";
        try {
            rl.InitRL(rl.robot_name + "/" + rl.config_name);
            loaded_ = true;
            rl.rl_init_done = true;
            // InitRL resizes state buffers; the next control update refreshes them.
        } catch (const std::exception& e) {
            std::cout << LOGGER::ERROR << "dog_w1 policy load failed: " << e.what() << std::endl;
            rl.fsm.RequestStateChange("RLFSMStatePassive");
        }
    }
    void Run() override { if (loaded_) RLControl(); }
    void Exit() override { rl.rl_init_done = false; }
    std::string CheckChange() override
    {
        if (!loaded_ || rl.control.current_keyboard == Input::Keyboard::P) return "RLFSMStatePassive";
        if (rl.control.current_keyboard == Input::Keyboard::Num0) return "RLFSMStateGetUp";
        if (rl.control.current_keyboard == Input::Keyboard::Num9) return "RLFSMStateGetDown";
        return state_name_;
    }
};
}

class DogW1FSMFactory : public FSMFactory
{
public:
    explicit DogW1FSMFactory(const std::string&) {}
    std::string GetType() const override { return "dog_w1"; }
    std::string GetInitialState() const override { return "RLFSMStatePassive"; }
    std::vector<std::string> GetSupportedStates() const override
    {
        return {"RLFSMStatePassive", "RLFSMStateGetUp", "RLFSMStateGetDown", "RLFSMStateCheck", "RLFSMStateRLLocomotion"};
    }
    std::shared_ptr<FSMState> CreateState(void* context, const std::string& name) override
    {
        auto* rl = static_cast<RL*>(context);
        if (name == "RLFSMStatePassive") return std::make_shared<dog_w1_fsm::Passive>(rl);
        if (name == "RLFSMStateGetUp") return std::make_shared<dog_w1_fsm::GetUp>(rl);
        if (name == "RLFSMStateGetDown") return std::make_shared<dog_w1_fsm::GetDown>(rl);
        if (name == "RLFSMStateCheck") return std::make_shared<dog_w1_fsm::Check>(rl);
        if (name == "RLFSMStateRLLocomotion") return std::make_shared<dog_w1_fsm::Locomotion>(rl);
        return nullptr;
    }
};
REGISTER_FSM_FACTORY(DogW1FSMFactory, "RLFSMStatePassive")
#endif
