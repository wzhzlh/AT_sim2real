// SPDX-License-Identifier: Apache-2.0
#ifndef DOG_W1_FSM_HPP
#define DOG_W1_FSM_HPP

#include <filesystem>
#include "fsm.hpp"
#include "rl_sdk.hpp"

namespace dog_w1_fsm
{
inline const char* PolicyForKey(const RL& rl, Input::Keyboard key)
{
    static constexpr const char* policies[] = {
        "robot_lab", "sand", "bridge", "gap", "stones", "tires", "wall", "slope", "bar"
    };
    if (key < Input::Keyboard::Num1 || key > Input::Keyboard::Num9) return nullptr;
    const auto* policy = policies[static_cast<int>(key) - static_cast<int>(Input::Keyboard::Num1)];
    if (key != Input::Keyboard::Num4 && key != Input::Keyboard::Num5) return policy;

    const auto folder = std::filesystem::path(POLICY_DIR) / "dog_w1" / policy;
    try {
        const auto config = YAML::LoadFile((folder / "config.yaml").string());
        const auto model = folder / config[std::string("dog_w1/") + policy]["model_name"].as<std::string>();
        if (!std::filesystem::is_regular_file(model))
            throw std::runtime_error("缺少双输入模型 " + model.string());
        auto path = folder / "metadata.yaml";
        if (!std::filesystem::exists(path)) path = folder / "policy_metadata.json";
        const auto metadata = YAML::LoadFile(path.string());
        if (metadata["requires_stones_controller"].as<bool>() ||
            metadata["action_mode"].as<std::string>() != "direct_joint_targets_normalized")
            throw std::runtime_error("需要直接输出关节动作的 Student");
        if (rl.lidar_elevation.empty()) throw std::runtime_error("等待有效雷达栅格");
    } catch (const std::exception& e) {
        std::cout << LOGGER::WARNING << policy << " 未切换: " << e.what() << std::endl;
        return nullptr;
    }
    return policy;
}

class Passive : public RLFSMState
{
public:
    explicit Passive(RL* rl) : RLFSMState(*rl, "RLFSMStatePassive") {}
    void Enter() override { std::cout << LOGGER::NOTE << "Entered passive mode. Press '0' (Keyboard) or 'A' (Gamepad) to switch to RLFSMStateGetUp." << std::endl; }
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
        std::cout << "当前关节角:" << rl.now_state.motor_state.q << std::endl;
    }
    void Run() override
    {
        std::vector<float> pre_target(pre_running_pos_, pre_running_pos_ + 16);
        auto stand_target = rl.params.Get<std::vector<float>>("default_dof_pos");
        if (stand_from_check_) {
            if (Interpolate(progress_pre_, rl.now_state.motor_state.q, pre_target, 3.0f, "Pre Getting up", true)) return;
            if (Interpolate(progress_, pre_target, stand_target, 3.0f, "Getting up", true)) return;
        } else {
            if (Interpolate(progress_pre_, rl.now_state.motor_state.q, pre_target, 1.0f, "Pre Getting up", true)) return;
            if (Interpolate(progress_, pre_target, stand_target, 2.0f, "Getting up", true)) return;
        }
    }
    void Exit() override {}
    std::string CheckChange() override
    {
        if (rl.control.current_keyboard == Input::Keyboard::P) return "RLFSMStatePassive";
        if (progress_ >= 1.0f) {
            if (const auto* policy = PolicyForKey(rl, rl.control.current_keyboard)) {
                rl.config_name = policy;
                return "RLFSMStateRLLocomotion";
            }
            if (rl.control.current_gamepad == Input::Gamepad::RB_DPadUp) {
                rl.config_name = "robot_lab";
                return "RLFSMStateRLLocomotion";
            }
            if (rl.control.current_keyboard == Input::Keyboard::L) return "RLFSMStateGetDown";
            if (rl.control.current_keyboard == Input::Keyboard::K ||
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
        std::cout << LOGGER::NOTE << "dog_w1 check pose. Press 0 to stand up, L to get down." << std::endl;
        std::cout << "当前关节角:" << rl.now_state.motor_state.q << std::endl;
    }
    void Run() override
    {
        std::vector<float> target(check_pos_, check_pos_ + 16);
        Interpolate(progress_, rl.now_state.motor_state.q, target, 5.0f, "RLFSMStateCheck", true);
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
            if (rl.control.current_keyboard == Input::Keyboard::L ||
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
                    2.0f, "Getting down", true);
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
        if (rl.config_name.empty()) rl.config_name = "robot_lab";
        rl.rl_init_done = false;
        rl.episode_length_buf = 0;
        rl.output_dof_pos_queue.clear();
        rl.output_dof_vel_queue.clear();
        rl.output_dof_tau_queue.clear();
        try {
            rl.InitRL(rl.robot_name + "/" + rl.config_name);
            loaded_ = true;
            rl.rl_init_done = true;
            // InitRL resizes state buffers; the next control update refreshes them.
        } catch (const std::exception& e) {
            std::cout << LOGGER::ERROR << "InitRL() failed: " << e.what() << std::endl;
            rl.fsm.RequestStateChange("RLFSMStatePassive");
        }
    }
    void Run() override
    {
        if (const auto* policy = PolicyForKey(rl, rl.control.current_keyboard);
            policy && rl.config_name != policy) {
            rl.config_name = policy;
            Enter();
            return;
        }
        if (!loaded_) return;
        if ((rl.config_name == "stones" || rl.config_name == "gap") && rl.lidar_elevation.empty()) {
            std::cout << LOGGER::WARNING << "雷达栅格失效，退出策略回到站立" << std::endl;
            rl.rl_init_done = false;
            rl.control.setVel(0, 0, 0);
            rl.fsm.RequestStateChange("RLFSMStateGetUp");
            return;
        }
        std::cout << "\r\033[K" << std::flush << LOGGER::INFO << "RL Controller [" << rl.config_name << "] x:" << rl.control.x << " y:" << rl.control.y << " yaw:" << rl.control.yaw << std::flush;
        RLControl();
    }
    void Exit() override { rl.rl_init_done = false; }
    std::string CheckChange() override
    {
        if (!loaded_ || rl.control.current_keyboard == Input::Keyboard::P) return "RLFSMStatePassive";
        if (rl.control.current_keyboard == Input::Keyboard::Num0) return "RLFSMStateGetUp";
        if (rl.control.current_keyboard == Input::Keyboard::L) return "RLFSMStateGetDown";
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
