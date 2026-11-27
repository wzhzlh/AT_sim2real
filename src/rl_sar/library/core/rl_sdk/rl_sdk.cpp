/*
 * Copyright (c) 2024-2025 Ziqi Fan
 * SPDX-License-Identifier: Apache-2.0
 */

#include "rl_sdk.hpp"
#include <cmath>

void RL::StateController(const RobotState<float>* state, RobotCommand<float>* command)
{
    auto updateState = [&](std::shared_ptr<FSMState> statePtr)
    {
        if (auto rl_fsm_state = std::dynamic_pointer_cast<RLFSMState>(statePtr))
        {
            rl_fsm_state->fsm_state = state;
            rl_fsm_state->fsm_command = command;
        }
    };
    for (auto& pair : fsm.states_)
    {
        updateState(pair.second);
    }

    fsm.Run();

    this->motiontime++;

    if (this->control.current_keyboard == Input::Keyboard::W)
    {
        this->control.x += 0.1f;
    }
    if (this->control.current_keyboard == Input::Keyboard::S)
    {
        this->control.x -= 0.1f;
    }
    if (this->control.current_keyboard == Input::Keyboard::A)
    {
        this->control.y += 0.1f;
    }
    if (this->control.current_keyboard == Input::Keyboard::D)
    {
        this->control.y -= 0.1f;
    }
    if (this->control.current_keyboard == Input::Keyboard::Q)
    {
        this->control.yaw += 0.1f;
    }
    if (this->control.current_keyboard == Input::Keyboard::E)
    {
        this->control.yaw -= 0.1f;
    }
    if (this->control.current_keyboard == Input::Keyboard::Space)
    {
        this->control.x = 0.0f;
        this->control.y = 0.0f;
        this->control.yaw = 0.0f;
    }
    // if (this->control.current_keyboard == Input::Keyboard::N || this->control.current_gamepad == Input::Gamepad::X)
    // {
    //     this->control.navigation_mode = !this->control.navigation_mode;
    //     std::cout << std::endl << LOGGER::INFO << "Navigation mode: " << (this->control.navigation_mode ? "ON" : "OFF") << std::endl;
    // }
}

std::vector<float> RL::ComputeObservation()
{
    std::vector<std::vector<float>> obs_list;

    for (const std::string &observation : this->params.Get<std::vector<std::string>>("observations"))
    {
        // ============= Base Observations =============
        if (observation == "phase")
        {
            if (this->gait_clock.Enabled())
            {
                // Command-driven clock: identical rule (start, hysteresis, stop)
                // to robot_lab.gait:TrotClock used by the training environment.
                obs_list.push_back(this->gait_clock.Observation());
            }
            else
            {
                // Legacy fallback for configs without a "gait_clock" block. It keeps
                // the phase running during stops, so it only matches tasks that
                // train the episode-time sine.
                const float cycle_time = this->params.Get<float>("cycle_time");
                if (cycle_time <= 0.0f)
                {
                    throw std::runtime_error("phase observation requires a positive cycle_time");
                }
                const float phase = 2.0f * std::acos(-1.0f) *
                    static_cast<float>(this->episode_length_buf) *
                    this->params.Get<float>("dt") * this->params.Get<int>("decimation") / cycle_time;
                obs_list.push_back({std::sin(phase), std::cos(phase)});
            }
        }
        else if (observation == "lin_vel")
        {
            obs_list.push_back(this->obs.lin_vel * this->params.Get<float>("lin_vel_scale"));
        }
        else if (observation == "ang_vel")
        {
            // MuJoCo and hardware provide angular velocity in the body frame.
            if (this->ang_vel_axis == "body")
            {
                obs_list.push_back(this->obs.ang_vel * this->params.Get<float>("ang_vel_scale"));
            }
            else if (this->ang_vel_axis == "world")
            {
                obs_list.push_back(QuatRotateInverse(this->obs.base_quat, this->obs.ang_vel) * this->params.Get<float>("ang_vel_scale"));
            }
        }
        else if (observation == "gravity_vec")
        {
            obs_list.push_back(QuatRotateInverse(this->obs.base_quat, this->obs.gravity_vec));
        }
        else if (observation == "commands")
        {
            obs_list.push_back(this->obs.commands * this->params.Get<std::vector<float>>("commands_scale"));
        }
        else if (observation == "dof_pos")
        {
            std::vector<float> dof_pos_rel = this->obs.dof_pos - this->params.Get<std::vector<float>>("default_dof_pos");
            for (int i : this->params.Get<std::vector<int>>("wheel_indices"))
            {
                dof_pos_rel[i] = 0.0f;
            }
            obs_list.push_back(dof_pos_rel * this->params.Get<float>("dof_pos_scale"));
        }
        else if (observation == "dof_vel")
        {
            obs_list.push_back(this->obs.dof_vel * this->params.Get<float>("dof_vel_scale"));
        }
        else if (observation == "actions")
        {
            obs_list.push_back(this->obs.actions);
        }
        // ============= Other Observations =============
        else if (observation == "whole_body_tracking/motion_command")
        {
            std::vector<float> motion_cmd;
            if (this->motion_loader)
            {
                auto joint_pos_sdk = this->motion_loader->GetJointPos();
                auto joint_vel_sdk = this->motion_loader->GetJointVel();
                auto joint_mapping = this->params.Get<std::vector<int>>("joint_mapping");
                std::vector<float> joint_pos_training(joint_mapping.size());
                std::vector<float> joint_vel_training(joint_mapping.size());
                for (size_t i = 0; i < joint_mapping.size(); ++i)
                {
                    joint_pos_training[i] = joint_pos_sdk[joint_mapping[i]];
                    joint_vel_training[i] = joint_vel_sdk[joint_mapping[i]];
                }
                motion_cmd.insert(motion_cmd.end(), joint_pos_training.begin(), joint_pos_training.end());
                motion_cmd.insert(motion_cmd.end(), joint_vel_training.begin(), joint_vel_training.end());
            }
            else
            {
                motion_cmd.resize(this->params.Get<int>("num_of_dofs") * 2, 0.0f);
            }
            obs_list.push_back(motion_cmd);
        }
        else if (observation == "whole_body_tracking/motion_anchor_ori_b")
        {
            std::vector<float> anchor_ori(6, 0.0f);
            if (this->motion_loader)
            {
                auto waist_sdk_indices = this->params.Get<std::vector<int>>("waist_joint_indices");
                std::vector<float> waist_angles = {
                    this->obs.dof_pos[InverseJointMapping(waist_sdk_indices[0])],
                    this->obs.dof_pos[InverseJointMapping(waist_sdk_indices[1])],
                    this->obs.dof_pos[InverseJointMapping(waist_sdk_indices[2])]
                };
                std::vector<float> robot_torso_quat_w = MotionLoader::ComputeTorsoQuat(this->obs.base_quat, waist_angles);
                std::vector<float> ref_torso_quat_w = this->motion_loader->GetAnchorQuat();
                std::vector<float> init_quat = this->motion_loader->GetInitQuat();
                std::vector<float> motion_anchor_quat_w = QuaternionMultiply(init_quat, ref_torso_quat_w);
                std::vector<float> robot_quat_inv = QuaternionConjugate(robot_torso_quat_w);
                std::vector<float> relative_quat = QuaternionMultiply(robot_quat_inv, motion_anchor_quat_w);
                std::vector<float> rot_matrix = QuaternionToRotationMatrix(relative_quat);
                anchor_ori = MatrixFirstTwoColumns(rot_matrix);
            }
            obs_list.push_back(anchor_ori);
        }
        else if (observation == "RoboMimic_Deploy/phase")
        {
            float motion_time = this->episode_length_buf * this->params.Get<float>("dt") * this->params.Get<int>("decimation");
            float count = motion_time;
            float phase = count / this->motion_length;
            std::vector<float> phase_vec = {phase};
            obs_list.push_back(phase_vec);
        }
    }

    this->obs_dims.clear();
    for (const auto& obs : obs_list)
    {
       this->obs_dims.push_back(obs.size());
    }

    std::vector<float> obs;
    for (const auto& obs_vec : obs_list)
    {
        obs.insert(obs.end(), obs_vec.begin(), obs_vec.end());
    }
    std::vector<float> clamped_obs = clamp(obs, -this->params.Get<float>("clip_obs"), this->params.Get<float>("clip_obs"));
    return clamped_obs;
}

void RL::InitObservations()
{
    this->obs.lin_vel = {0.0f, 0.0f, 0.0f};
    this->obs.ang_vel = {0.0f, 0.0f, 0.0f};
    this->obs.gravity_vec = {0.0f, 0.0f, -1.0f};
    this->obs.commands = {0.0f, 0.0f, 0.0f};
    this->obs.base_quat = {0.0f, 0.0f, 0.0f, 1.0f};
    this->obs.dof_pos = this->params.Get<std::vector<float>>("default_dof_pos");
    this->obs.dof_vel.clear();
    this->obs.dof_vel.resize(this->params.Get<int>("num_of_dofs"), 0.0f);
    this->obs.actions.clear();
    this->obs.actions.resize(this->params.Get<int>("num_of_dofs"), 0.0f);
    this->ComputeObservation();
}

void RL::InitOutputs()
{
    int num_of_dofs = this->params.Get<int>("num_of_dofs");
    this->output_dof_tau.clear();
    this->output_dof_tau.resize(num_of_dofs, 0.0f);
    this->output_dof_pos = this->params.Get<std::vector<float>>("default_dof_pos");
    this->output_dof_vel.clear();
    this->output_dof_vel.resize(num_of_dofs, 0.0f);
}

void RL::InitControl()
{
    this->control.x = 0.0f;
    this->control.y = 0.0f;
    this->control.yaw = 0.0f;
}

size_t RL::GetConfiguredPolicyInputDim(size_t observation_dim) const
{
    const auto observations_history = this->params.Get<std::vector<int>>("observations_history");
    if (observations_history.empty())
    {
        return observation_dim;
    }
    return observation_dim * observations_history.size();
}

void RL::ValidateObservationConfig(const std::vector<float>& observation) const
{
    const int num_observations = this->params.Get<int>("num_observations");
    if (num_observations <= 0)
    {
        throw std::runtime_error("num_observations must be positive, got " + std::to_string(num_observations));
    }

    if (observation.size() != static_cast<size_t>(num_observations))
    {
        throw std::runtime_error(
            "Observation dimension mismatch: config num_observations=" + std::to_string(num_observations) +
            ", computed observation_dim=" + std::to_string(observation.size()));
    }

    if (this->params.Has("expected_observations"))
    {
        const auto observations = this->params.Get<std::vector<std::string>>("observations");
        const auto expected_observations = this->params.Get<std::vector<std::string>>("expected_observations");
        if (observations != expected_observations)
        {
            throw std::runtime_error(
                "Observation term order mismatch: configured observations do not match expected_observations.");
        }
    }

    this->ValidateJointMapping();

    const auto observations_history = this->params.Get<std::vector<int>>("observations_history");
    const std::string history_priority = this->params.Get<std::string>("observations_history_priority", "time");
    if (history_priority != "time" && history_priority != "term")
    {
        throw std::runtime_error(
            "Unsupported observations_history_priority='" + history_priority + "'. Expected 'time' or 'term'.");
    }

    for (int history_index : observations_history)
    {
        if (history_index < 0)
        {
            throw std::runtime_error(
                "observations_history contains negative index " + std::to_string(history_index) +
                ". 0 must be the latest observation.");
        }
    }

    const size_t policy_input_dim = this->GetConfiguredPolicyInputDim(observation.size());
    if (!observations_history.empty())
    {
        const size_t expected_history_input_dim = static_cast<size_t>(num_observations) * observations_history.size();
        if (policy_input_dim != expected_history_input_dim)
        {
            throw std::runtime_error(
                "Policy input dimension mismatch: model_input_dim=" + std::to_string(policy_input_dim) +
                ", num_observations * len(observations_history)=" + std::to_string(expected_history_input_dim));
        }
    }

    if (this->params.Has("expected_policy_input_dim"))
    {
        const int expected_policy_input_dim = this->params.Get<int>("expected_policy_input_dim");
        if (expected_policy_input_dim <= 0)
        {
            throw std::runtime_error(
                "expected_policy_input_dim must be positive, got " + std::to_string(expected_policy_input_dim));
        }
        if (policy_input_dim != static_cast<size_t>(expected_policy_input_dim))
        {
            throw std::runtime_error(
                "Policy input dimension mismatch: configured model_input_dim=" + std::to_string(policy_input_dim) +
                ", expected_policy_input_dim=" + std::to_string(expected_policy_input_dim));
        }
    }

    if (this->params.Has("expected_history_layout"))
    {
        const std::string expected_history_layout = this->params.Get<std::string>("expected_history_layout");
        if (expected_history_layout != "time_major_current_to_oldest" &&
            expected_history_layout != "time_major_oldest_to_current")
        {
            throw std::runtime_error(
                "Unsupported expected_history_layout='" + expected_history_layout +
                "'. Supported: time_major_current_to_oldest, time_major_oldest_to_current.");
        }
        if (observations_history.empty())
        {
            throw std::runtime_error(
                "expected_history_layout is set, but observations_history is empty.");
        }
        if (history_priority != "time")
        {
            throw std::runtime_error(
                "expected_history_layout requires observations_history_priority='time'.");
        }
        for (size_t i = 0; i < observations_history.size(); ++i)
        {
            const int expected_index = expected_history_layout == "time_major_current_to_oldest"
                ? static_cast<int>(i)
                : static_cast<int>(observations_history.size() - 1 - i);
            if (observations_history[i] != expected_index)
            {
                throw std::runtime_error(
                    "expected_history_layout=" + expected_history_layout +
                    " requires sequential history indices in the specified order. " +
                    std::string("Mismatch at position ") + std::to_string(i) +
                    ": got " + std::to_string(observations_history[i]));
            }
        }
    }
}

void RL::ValidateJointMapping() const
{
    if (!this->params.Has("expected_joint_mapping"))
    {
        return;
    }
    const auto joint_mapping = this->params.Get<std::vector<int>>("joint_mapping");
    const auto expected_joint_mapping = this->params.Get<std::vector<int>>("expected_joint_mapping");
    if (joint_mapping != expected_joint_mapping)
    {
        throw std::runtime_error("Joint mapping mismatch: configured joint_mapping does not match expected_joint_mapping.");
    }
}

void RL::ValidateLoadedModel(const std::string& model_path, size_t expected_input_dim, size_t expected_output_dim) const
{
    if (!this->model)
    {
        throw std::runtime_error("Cannot validate model input before loading model: " + model_path);
    }

    std::vector<float> dummy_input(expected_input_dim, 0.0f);
    try
    {
        const auto output = this->model->forward({dummy_input});
        if (output.size() != expected_output_dim)
        {
            throw std::runtime_error(
                "model output dimension=" + std::to_string(output.size()) +
                ", expected num_of_dofs=" + std::to_string(expected_output_dim));
        }
    }
    catch (const std::exception& e)
    {
        throw std::runtime_error(
            "Model input dimension check failed for '" + model_path + "': configured input_dim=" +
            std::to_string(expected_input_dim) + ", model rejected the dummy input or output: " + e.what());
    }
}

void RL::ConfigureGaitClock()
{
    const float control_dt = this->params.Get<float>("dt") * static_cast<float>(this->params.Get<int>("decimation"));
    const bool clock_enabled = this->gait_clock.ConfigureFromYaml(this->params.config_node["gait_clock"], control_dt);

    const auto observations = this->params.Get<std::vector<std::string>>("observations");  // avoid dangling reference
    const bool uses_phase = std::find(observations.begin(), observations.end(), "phase") != observations.end();
    if (clock_enabled && this->gait_clock.AdvancesBeforeObservation())
    {
        std::cout << LOGGER::INFO << "Command-reset gait phase enabled (DogW1Phase), cycle_time="
                  << this->gait_clock.Config().cycle_time << std::endl;
    }
    else if (clock_enabled)
    {
        const GaitClockCfg &cfg = this->gait_clock.Config();
        std::cout << LOGGER::INFO << "Gait clock enabled: cycle_time=" << cfg.cycle_time
                  << " duty_factor=" << cfg.duty_factor
                  << " enter(linear/yaw)=" << cfg.linear_enter << "/" << cfg.angular_enter
                  << " exit(linear/yaw)=" << cfg.linear_exit << "/" << cfg.angular_exit << std::endl;
    }
    else if (uses_phase)
    {
        std::cout << LOGGER::WARNING
                  << "No 'gait_clock' block found; the phase observation uses the episode-time sine. "
                  << "Policies trained with robot_lab.gait:TrotClock need the exported gait_clock parameters."
                  << std::endl;
    }
}

void RL::UpdateGaitClock()
{
    if (!this->gait_clock.Enabled())
    {
        return;
    }
    const float control_dt = this->params.Get<float>("dt") * static_cast<float>(this->params.Get<int>("decimation"));
    this->gait_clock.Update(this->obs.commands, control_dt);
}

void RL::InitJointNum(size_t num_joints)
{
    this->robot_state.motor_state.resize(num_joints);
    this->start_state.motor_state.resize(num_joints);
    this->now_state.motor_state.resize(num_joints);
    this->robot_command.motor_command.resize(num_joints);
}

void RL::InitRL(std::string robot_config_path)
{
    std::lock_guard<std::mutex> lock(this->model_mutex);

    this->ReadYaml(robot_config_path, "config.yaml");

    // The gait clock must be configured before the first observation is built,
    // because the phase observation reads it directly.
    this->ConfigureGaitClock();

    // init joint num first
    this->InitJointNum(this->params.Get<int>("num_of_dofs"));

    // Fresh policy session: the parking brake must capture the current wheel
    // angles again instead of holding a stale pose from the previous episode.
    this->wheel_brake_locked_ = false;
    this->wheel_brake_hold_.clear();
    this->wheel_brake_dq_filt_.clear();
    this->wheel_brake_tau_.clear();

    // init rl
    this->InitObservations();
    this->InitOutputs();
    this->InitControl();
    std::vector<float> initial_observation = this->ComputeObservation();
    this->ValidateObservationConfig(initial_observation);
    const size_t configured_policy_input_dim = this->GetConfiguredPolicyInputDim(initial_observation.size());
    const int num_of_dofs = this->params.Get<int>("num_of_dofs");
    const int expected_num_actions = this->params.Get<int>("expected_num_actions", num_of_dofs);
    if (expected_num_actions <= 0 || expected_num_actions != num_of_dofs)
    {
        throw std::runtime_error(
            "expected_num_actions must be positive and equal num_of_dofs; got expected_num_actions=" +
            std::to_string(expected_num_actions) + ", num_of_dofs=" + std::to_string(num_of_dofs));
    }

    // init obs history
    const auto& observations_history = this->params.Get<std::vector<int>>("observations_history");  // avoid dangling reference
    if (!observations_history.empty())
    {
        int history_length = *std::max_element(observations_history.begin(), observations_history.end()) + 1;
        this->history_obs_buf = ObservationBuffer(1, this->obs_dims, history_length, this->params.Get<std::string>("observations_history_priority"));
        // Pre-fill every history slot with the current observation so that the
        // first few control cycles do not feed zero-filled stale frames to the
        // policy. This mirrors the training-side reset behaviour where the
        // observation buffer is initialised with the initial observation.
        this->history_obs_buf.reset({0}, initial_observation);
    }

    // init model
    std::string model_path = std::string(POLICY_DIR) + "/" + robot_config_path + "/" + this->params.Get<std::string>("model_name");
    this->model = InferenceRuntime::ModelFactory::load_model(model_path);
    if (!this->model)
    {
        throw std::runtime_error("Failed to load model from: " + model_path);
    }
    this->ValidateLoadedModel(model_path, configured_policy_input_dim, static_cast<size_t>(expected_num_actions));
}

void RL::ComputeOutput(const std::vector<float> &actions, std::vector<float> &output_dof_pos, std::vector<float> &output_dof_vel, std::vector<float> &output_dof_tau)
{
    std::vector<float> actions_scaled = actions * this->params.Get<std::vector<float>>("action_scale");
    std::vector<float> pos_actions_scaled = actions_scaled;
    std::vector<float> vel_actions_scaled(actions.size(), 0.0f);
    for (int i : this->params.Get<std::vector<int>>("wheel_indices"))
    {
        pos_actions_scaled[i] = 0.0f;
        vel_actions_scaled[i] = actions_scaled[i];
    }
    std::vector<float> all_actions_scaled = pos_actions_scaled + vel_actions_scaled;
    output_dof_pos = pos_actions_scaled + this->params.Get<std::vector<float>>("default_dof_pos");
    output_dof_vel = vel_actions_scaled;
    output_dof_tau = this->params.Get<std::vector<float>>("rl_kp") * (all_actions_scaled + this->params.Get<std::vector<float>>("default_dof_pos") - this->obs.dof_pos) - this->params.Get<std::vector<float>>("rl_kd") * this->obs.dof_vel;
    output_dof_tau = clamp(output_dof_tau, -this->params.Get<std::vector<float>>("torque_limits"), this->params.Get<std::vector<float>>("torque_limits"));
}

void RL::ApplyWheelBrake(const RobotState<float> &state, RobotCommand<float> *command)
{
    // Only robots that opt in through the full brake_* yaml block get this behaviour.
    static const std::vector<std::string> required = {
        "brake_translation_threshold", "brake_yaw_threshold",
        "brake_stiffness", "brake_damping", "brake_effort_limit", "wheel_indices"};
    for (const auto &key : required)
        if (!this->params.Has(key))
            return;

    const float trans_th = this->params.Get<float>("brake_translation_threshold");
    const float yaw_th = this->params.Get<float>("brake_yaw_threshold");
    const float stiffness = this->params.Get<float>("brake_stiffness");
    const float damping = this->params.Get<float>("brake_damping");
    const float effort_limit = this->params.Get<float>("brake_effort_limit");
    // Anti-chatter guards. A wheel has a tiny inertia, so an unfiltered position
    // hold sampled a few milliseconds apart turns encoder noise, packet latency
    // and torque saturation into an audible limit cycle.
    const float deadband = this->params.Get<float>("brake_deadband", 0.02f);
    const float slew_rate = this->params.Get<float>("brake_slew_rate", 30.0f);
    const float stop_vel = this->params.Get<float>("brake_stop_velocity", 2.0f);
    const float dq_alpha = this->params.Get<float>("brake_dq_alpha", 0.2f);
    const float dt = this->params.Get<float>("dt", 0.005f);
    const auto wheel_indices = this->params.Get<std::vector<int>>("wheel_indices");

    // A size change means a different wheel set or a fresh session: drop the
    // lock so the next stationary step captures the current wheel angles.
    if (this->wheel_brake_hold_.size() != wheel_indices.size())
    {
        this->wheel_brake_hold_.assign(wheel_indices.size(), 0.0f);
        this->wheel_brake_dq_filt_.assign(wheel_indices.size(), 0.0f);
        this->wheel_brake_tau_.assign(wheel_indices.size(), 0.0f);
        this->wheel_brake_locked_ = false;
    }

    // Filter the wheel speeds: the raw feedback is quantized by the encoder and
    // would otherwise drive the damping term as broadband torque noise. The stop
    // check below uses the raw value so the filter lag cannot arm the hold early.
    float max_raw_speed = 0.0f;
    for (size_t k = 0; k < wheel_indices.size(); ++k)
    {
        const int idx = wheel_indices[k];
        this->wheel_brake_dq_filt_[k] +=
            dq_alpha * (state.motor_state.dq[idx] - this->wheel_brake_dq_filt_[k]);
        max_raw_speed = std::max(max_raw_speed, std::abs(state.motor_state.dq[idx]));
    }

    const bool stationary = std::abs(this->control.x) < trans_th &&
                            std::abs(this->control.y) < trans_th &&
                            std::abs(this->control.yaw) < yaw_th;
    // Never capture a rolling wheel: the position error would flip the effort to
    // the limit in one control step and hammer the gearbox forwards and backwards.
    const bool stopped = max_raw_speed < stop_vel;
    const bool hold = stationary && stopped;
    const bool capture = hold && !this->wheel_brake_locked_;
    this->wheel_brake_locked_ = hold;

    for (size_t k = 0; k < wheel_indices.size(); ++k)
    {
        const int idx = wheel_indices[k];
        const float pos = state.motor_state.q[idx];
        if (capture)
            this->wheel_brake_hold_[k] = pos;
        if (!stationary)
        {
            // Keep the policy velocity target, but clear any feedforward effort
            // left over from the previous locked step so braking cannot persist.
            this->wheel_brake_tau_[k] = 0.0f;
            command->motor_command.tau[idx] = 0.0f;
            continue;
        }

        command->motor_command.dq[idx] = 0.0f;
        command->motor_command.kp[idx] = 0.0f;
        command->motor_command.q[idx] = pos;
        if (!this->wheel_brake_locked_)
        {
            // Still rolling: only zero the speed target and let the existing
            // speed loop decelerate; the position hold engages once it stops.
            this->wheel_brake_tau_[k] = 0.0f;
            command->motor_command.tau[idx] = 0.0f;
            continue;
        }

        // Match robot_lab: zero velocity target plus a clamped position-hold
        // effort, but with a deadband and a slew limit so that small sensor noise
        // cannot be amplified into a buzz.
        float error = this->wheel_brake_hold_[k] - pos;
        if (std::abs(error) < deadband) error = 0.0f;
        const float effort = std::clamp(stiffness * error - damping * this->wheel_brake_dq_filt_[k],
                                        -effort_limit, effort_limit);
        const float max_step = slew_rate * dt;
        this->wheel_brake_tau_[k] +=
            std::clamp(effort - this->wheel_brake_tau_[k], -max_step, max_step);
        command->motor_command.tau[idx] = this->wheel_brake_tau_[k];
    }
}

int RL::InverseJointMapping(int idx) const
{
    auto joint_mapping = this->params.Get<std::vector<int>>("joint_mapping");
    for (size_t i = 0; i < joint_mapping.size(); ++i) {
        if (joint_mapping[i] == idx) return (int)i;
    }
    return -1;
}

void RL::TorqueProtect(const std::vector<float>& origin_output_dof_tau)
{
    std::vector<int> out_of_range_indices;
    std::vector<float> out_of_range_values;
    for (size_t i = 0; i < origin_output_dof_tau.size(); ++i)
    {
        float torque_value = origin_output_dof_tau[i];
        float limit_lower = -this->params.Get<std::vector<float>>("torque_limits")[i];
        float limit_upper = this->params.Get<std::vector<float>>("torque_limits")[i];

        if (torque_value < limit_lower || torque_value > limit_upper)
        {
            out_of_range_indices.push_back(i);
            out_of_range_values.push_back(torque_value);
        }
    }
    if (!out_of_range_indices.empty())
    {
        for (size_t i = 0; i < out_of_range_indices.size(); ++i)
        {
            int index = out_of_range_indices[i];
            float value = out_of_range_values[i];
            float limit_lower = -this->params.Get<std::vector<float>>("torque_limits")[index];
            float limit_upper = this->params.Get<std::vector<float>>("torque_limits")[index];

            std::cout << LOGGER::WARNING << "Torque(" << index + 1 << ")=" << value << " out of range(" << limit_lower << ", " << limit_upper << ")" << std::endl;
        }
        // Just a reminder, no protection
        // this->control.SetKeyboard(Input::Keyboard::P);
        std::cout << LOGGER::INFO << "Switching to STATE_POS_GETDOWN"<< std::endl;
    }
}

void RL::AttitudeProtect(const std::vector<float> &quaternion, float pitch_threshold, float roll_threshold)
{
    // Use QuaternionToEuler from vector_math.hpp
    std::vector<float> euler = QuaternionToEuler(quaternion);
    float roll = euler[0] * 57.2958f;   // Convert to degrees
    float pitch = euler[1] * 57.2958f;

    if (std::fabs(roll) > roll_threshold)
    {
        this->control.SetKeyboard(Input::Keyboard::P);
        std::cout << LOGGER::WARNING << "Roll exceeds " << roll_threshold << " degrees. Current: " << roll << " degrees." << std::endl;
    }
    if (std::fabs(pitch) > pitch_threshold)
    {
        this->control.SetKeyboard(Input::Keyboard::P);
        std::cout << LOGGER::WARNING << "Pitch exceeds " << pitch_threshold << " degrees. Current: " << pitch << " degrees." << std::endl;
    }
}

#include <termios.h>
#include <sys/ioctl.h>
#include <fcntl.h>
#include <unistd.h>

static int kbhit()
{
    static bool initialized = false;
    static termios original_term;

    // Initialize terminal to non-canonical mode on first call
    if (!initialized)
    {
        tcgetattr(STDIN_FILENO, &original_term);

        termios new_term = original_term;
        new_term.c_lflag &= ~(ICANON | ECHO);  // Disable canonical mode and echo
        new_term.c_cc[VMIN] = 0;   // Non-blocking read
        new_term.c_cc[VTIME] = 0;  // No timeout

        tcsetattr(STDIN_FILENO, TCSANOW, &new_term);

        // Register cleanup function to restore terminal on exit
        static bool cleanup_registered = false;
        if (!cleanup_registered)
        {
            std::atexit([]() {
                tcsetattr(STDIN_FILENO, TCSANOW, &original_term);
            });
            cleanup_registered = true;
        }

        initialized = true;
    }

    // Non-blocking read of a single character
    char c;
    int result = read(STDIN_FILENO, &c, 1);

    return (result == 1) ? (unsigned char)c : -1;
}

void RL::KeyboardInterface()
{
    int c = kbhit();
    if (c > 0)
    {
        switch (c)
        {
        case '0': this->control.SetKeyboard(Input::Keyboard::Num0); break;
        case '1': this->control.SetKeyboard(Input::Keyboard::Num1); break;
        case '2': this->control.SetKeyboard(Input::Keyboard::Num2); break;
        case '3': this->control.SetKeyboard(Input::Keyboard::Num3); break;
        case '4': this->control.SetKeyboard(Input::Keyboard::Num4); break;
        case '5': this->control.SetKeyboard(Input::Keyboard::Num5); break;
        case '6': this->control.SetKeyboard(Input::Keyboard::Num6); break;
        case '7': this->control.SetKeyboard(Input::Keyboard::Num7); break;
        case '8': this->control.SetKeyboard(Input::Keyboard::Num8); break;
        case '9': this->control.SetKeyboard(Input::Keyboard::Num9); break;
        case 'a': case 'A': this->control.SetKeyboard(Input::Keyboard::A); break;
        case 'b': case 'B': this->control.SetKeyboard(Input::Keyboard::B); break;
        case 'c': case 'C': this->control.SetKeyboard(Input::Keyboard::C); break;
        case 'd': case 'D': this->control.SetKeyboard(Input::Keyboard::D); break;
        case 'e': case 'E': this->control.SetKeyboard(Input::Keyboard::E); break;
        case 'f': case 'F': this->control.SetKeyboard(Input::Keyboard::F); break;
        case 'g': case 'G': this->control.SetKeyboard(Input::Keyboard::G); break;
        case 'h': case 'H': this->control.SetKeyboard(Input::Keyboard::H); break;
        case 'i': case 'I': this->control.SetKeyboard(Input::Keyboard::I); break;
        case 'j': case 'J': this->control.SetKeyboard(Input::Keyboard::J); break;
        case 'k': case 'K': this->control.SetKeyboard(Input::Keyboard::K); break;
        case 'l': case 'L': this->control.SetKeyboard(Input::Keyboard::L); break;
        case 'm': case 'M': this->control.SetKeyboard(Input::Keyboard::M); break;
        case 'n': case 'N': this->control.SetKeyboard(Input::Keyboard::N); break;
        case 'o': case 'O': this->control.SetKeyboard(Input::Keyboard::O); break;
        case 'p': case 'P': this->control.SetKeyboard(Input::Keyboard::P); break;
        case 'q': case 'Q': this->control.SetKeyboard(Input::Keyboard::Q); break;
        case 'r': case 'R': this->control.SetKeyboard(Input::Keyboard::R); break;
        case 's': case 'S': this->control.SetKeyboard(Input::Keyboard::S); break;
        case 't': case 'T': this->control.SetKeyboard(Input::Keyboard::T); break;
        case 'u': case 'U': this->control.SetKeyboard(Input::Keyboard::U); break;
        case 'v': case 'V': this->control.SetKeyboard(Input::Keyboard::V); break;
        case 'w': case 'W': this->control.SetKeyboard(Input::Keyboard::W); break;
        case 'x': case 'X': this->control.SetKeyboard(Input::Keyboard::X); break;
        case 'y': case 'Y': this->control.SetKeyboard(Input::Keyboard::Y); break;
        case 'z': case 'Z': this->control.SetKeyboard(Input::Keyboard::Z); break;
        case ' ': this->control.SetKeyboard(Input::Keyboard::Space); break;
        case '\n': case '\r': this->control.SetKeyboard(Input::Keyboard::Enter); break;
        case 27:  // Escape sequence (for arrow keys on Unix/Linux/macOS)
        {
            char seq[2];
            // Try to read escape sequence non-blockingly
            if (read(STDIN_FILENO, &seq[0], 1) == 1)
            {
                if (seq[0] == '[')
                {
                    if (read(STDIN_FILENO, &seq[1], 1) == 1)
                    {
                        switch (seq[1])
                        {
                        case 'A': this->control.SetKeyboard(Input::Keyboard::Up); break;
                        case 'B': this->control.SetKeyboard(Input::Keyboard::Down); break;
                        case 'C': this->control.SetKeyboard(Input::Keyboard::Right); break;
                        case 'D': this->control.SetKeyboard(Input::Keyboard::Left); break;
                        default: break;
                        }
                    }
                }
                else
                {
                    // Plain escape key
                    this->control.SetKeyboard(Input::Keyboard::Escape);
                }
            }
            else
            {
                // Plain escape key
                this->control.SetKeyboard(Input::Keyboard::Escape);
            }
        } break;
        default:  break;
        }
    }
}

template <typename T>
std::vector<T> ReadVectorFromYaml(const YAML::Node &node)
{
    std::vector<T> values;
    for (const auto &val : node)
    {
        values.push_back(val.as<T>());
    }
    return values;
}

void RL::ReadYaml(const std::string& file_path, const std::string& file_name)
{
    std::string config_path = std::string(POLICY_DIR) + "/" + file_path + "/" + file_name;
    YAML::Node config;
    try
    {
        YAML::Node root = YAML::LoadFile(config_path);
        config = root[file_path];
    }
    catch (YAML::BadFile &e)
    {
        throw std::runtime_error("The file '" + config_path + "' does not exist");
    }

    if (!config || !config.IsMap())
    {
        throw std::runtime_error(
            "Failed to load config section '" + file_path + "' from '" + config_path + "'");
    }

    for (auto it = config.begin(); it != config.end(); ++it)
    {
        std::string key = it->first.as<std::string>();
        this->params.config_node[key] = it->second;
    }
}

void RL::CSVInit(std::string robot_path)
{
    csv_filename = std::string(POLICY_DIR) + "/" + robot_path + "/motor";

    // Uncomment these lines if need timestamp for file name
    // auto now = std::chrono::system_clock::now();
    // std::time_t now_c = std::chrono::system_clock::to_time_t(now);
    // std::stringstream ss;
    // ss << std::put_time(std::localtime(&now_c), "%Y%m%d%H%M%S");
    // std::string timestamp = ss.str();
    // csv_filename += "_" + timestamp;

    csv_filename += ".csv";
    std::ofstream file(csv_filename.c_str());

    for(int i = 0; i < this->params.Get<int>("num_of_dofs"); ++i) { file << "tau_cal_" << i << ","; }
    for(int i = 0; i < this->params.Get<int>("num_of_dofs"); ++i) { file << "tau_est_" << i << ","; }
    for(int i = 0; i < this->params.Get<int>("num_of_dofs"); ++i) { file << "joint_pos_" << i << ","; }
    for(int i = 0; i < this->params.Get<int>("num_of_dofs"); ++i) { file << "joint_pos_target_" << i << ","; }
    for(int i = 0; i < this->params.Get<int>("num_of_dofs"); ++i) { file << "joint_vel_" << i << ","; }

    file << std::endl;

    file.close();
}

void RL::CSVLogger(const std::vector<float>& torque, const std::vector<float>& tau_est, const std::vector<float>& joint_pos, const std::vector<float>& joint_pos_target, const std::vector<float>& joint_vel)
{
    std::ofstream file(csv_filename.c_str(), std::ios_base::app);

    for(int i = 0; i < this->params.Get<int>("num_of_dofs"); ++i) { file << torque[i] << ","; }
    for(int i = 0; i < this->params.Get<int>("num_of_dofs"); ++i) { file << tau_est[i] << ","; }
    for(int i = 0; i < this->params.Get<int>("num_of_dofs"); ++i) { file << joint_pos[i] << ","; }
    for(int i = 0; i < this->params.Get<int>("num_of_dofs"); ++i) { file << joint_pos_target[i] << ","; }
    for(int i = 0; i < this->params.Get<int>("num_of_dofs"); ++i) { file << joint_vel[i] << ","; }

    file << std::endl;

    file.close();
}

bool RLFSMState::Interpolate(
    float& percent,
    const std::vector<float>& start_pos,
    const std::vector<float>& target_pos,
    float duration_seconds,
    const std::string& description,
    bool use_fixed_gains)
{
    if (percent >= 1.0f)
    {
        return false;
    }

    if (percent == 0.0f)
    {
        float max_diff = 0.0f;
        for (size_t i = 0; i < start_pos.size() && i < target_pos.size(); ++i)
        {
            max_diff = std::max(max_diff, std::abs(start_pos[i] - target_pos[i]));
        }

        if (max_diff < 0.1f)
        {
            percent = 1.0f;
        }
    }

    int required_frames = std::max(1, static_cast<int>(std::ceil(duration_seconds / rl.params.Get<float>("dt"))));
    float step = 1.0f / required_frames;

    percent += step;
    percent = std::min(percent, 1.0f);

    auto kp = use_fixed_gains ? rl.params.Get<std::vector<float>>("fixed_kp") : rl.params.Get<std::vector<float>>("rl_kp");
    auto kd = use_fixed_gains ? rl.params.Get<std::vector<float>>("fixed_kd") : rl.params.Get<std::vector<float>>("rl_kd");

    for (int i = 0; i < rl.params.Get<int>("num_of_dofs"); ++i)
    {
        fsm_command->motor_command.q[i] = (1 - percent) * start_pos[i] + percent * target_pos[i];
        fsm_command->motor_command.dq[i] = 0;
        fsm_command->motor_command.kp[i] = kp[i];
        fsm_command->motor_command.kd[i] = kd[i];
        fsm_command->motor_command.tau[i] = 0;
    }

    if (!description.empty())
    {
        LOGGER::PrintProgress(percent, description);
    }

    if (percent >= 1.0f)
    {
        return false;
    }

    return true;
}

void RLFSMState::RLControl()
{
    std::vector<float> _output_dof_pos, _output_dof_vel;
    if (rl.output_dof_pos_queue.try_pop(_output_dof_pos) && rl.output_dof_vel_queue.try_pop(_output_dof_vel))
    {
        for (int i = 0; i < rl.params.Get<int>("num_of_dofs"); ++i)
        {
            if (!_output_dof_pos.empty())
            {
                fsm_command->motor_command.q[i] = _output_dof_pos[i];
            }
            if (!_output_dof_vel.empty())
            {
                fsm_command->motor_command.dq[i] = _output_dof_vel[i];
            }
            fsm_command->motor_command.kp[i] = rl.params.Get<std::vector<float>>("rl_kp")[i];
            fsm_command->motor_command.kd[i] = rl.params.Get<std::vector<float>>("rl_kd")[i];
            fsm_command->motor_command.tau[i] = 0;
        }
    }
}
