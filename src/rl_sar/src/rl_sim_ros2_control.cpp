// SPDX-License-Identifier: Apache-2.0
#include "rl_sim_ros2_control.hpp"
#include "fsm_all.hpp"
#include <pluginlib/class_list_macros.hpp>
#include <algorithm>
#include <cctype>
#include <cmath>
#include <stdexcept>

namespace rl_sar
{
namespace
{
const std::vector<std::string> imu_interfaces = {
    "orientation.w", "orientation.x", "orientation.y", "orientation.z",
    "angular_velocity.x", "angular_velocity.y", "angular_velocity.z",
    "linear_acceleration.x", "linear_acceleration.y", "linear_acceleration.z"};

Input::Keyboard ParseKey(const std::string& text)
{
    if (text == "space" || text == " ") return Input::Keyboard::Space;
    if (text.size() != 1) return Input::Keyboard::None;
    const auto c = static_cast<unsigned char>(text.front());
    if (c >= '0' && c <= '9')
        return static_cast<Input::Keyboard>(static_cast<int>(Input::Keyboard::Num0) + c - '0');
    const int upper = std::toupper(c);
    if (upper >= 'A' && upper <= 'Z')
        return static_cast<Input::Keyboard>(static_cast<int>(Input::Keyboard::A) + upper - 'A');
    return Input::Keyboard::None;
}
}

controller_interface::CallbackReturn RLSimController::on_init()
{
    auto_declare<bool>("stones_residual", false);
    auto_declare<std::string>("robot_name", "atdog3");
    auto_declare<std::string>("imu_name", "imu");
    auto_declare<std::string>("cmd_vel_topic", "/cmd_vel");
    auto_declare<std::string>("keyboard_topic", "/rl_sim/keyboard");
    return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn RLSimController::on_configure(const rclcpp_lifecycle::State&)
{
    try {
        robot_name = get_node()->get_parameter("robot_name").as_string();
        direct_stones = robot_name == "dog_w1";
        imu_name_ = get_node()->get_parameter("imu_name").as_string();
        ang_vel_axis = "body";
        ReadYaml(robot_name, "base.yaml");
        joints_ = params.Get<std::vector<std::string>>("joint_names");
        if (joints_.size() != static_cast<size_t>(params.Get<int>("num_of_dofs")))
            throw std::runtime_error("joint_names size must match num_of_dofs");
        control_dt_ = params.Get<float>("dt");
        policy_dt_ = control_dt_ * params.Get<int>("decimation");
        if (control_dt_ <= 0 || policy_dt_ < control_dt_)
            throw std::runtime_error("dt and decimation must be positive");
        // Runtime buffers only; the FSM is built on activation so it is created once.
        Reset();
        if (robot_name == "dog_w1") {
            elevation_.Subscribe(get_node());
            residual_stones = get_node()->get_parameter("stones_residual").as_bool();
            if (residual_stones) stones_.Subscribe(get_node(), *this, true);
            history_pub_ = rclcpp::create_publisher<std_msgs::msg::Float32MultiArray>(
                *get_node(), "/dog_w1/policy_history", rclcpp::SensorDataQoS().keep_last(1));
        } else
            history_pub_.reset();
        velocity_sub_ = get_node()->create_subscription<geometry_msgs::msg::Twist>(
            get_node()->get_parameter("cmd_vel_topic").as_string(), 1,
            [this](geometry_msgs::msg::Twist::ConstSharedPtr msg) {
                if (!std::isfinite(msg->linear.x) || !std::isfinite(msg->linear.y) ||
                    !std::isfinite(msg->angular.z)) return;
                std::lock_guard<std::mutex> lock(input_mutex_);
                velocity_ = *msg;
                velocity_pending_ = true;
            });
        keyboard_sub_ = get_node()->create_subscription<std_msgs::msg::String>(
            get_node()->get_parameter("keyboard_topic").as_string(), 10,
            [this](std_msgs::msg::String::ConstSharedPtr msg) {
                const auto key = ParseKey(msg->data);
                if (key == Input::Keyboard::None) return;
                std::lock_guard<std::mutex> lock(input_mutex_);
                if (keys_.size() < 32) keys_.push_back(key);
            });
    } catch (const std::exception& e) {
        RCLCPP_ERROR(get_node()->get_logger(), "%s", e.what());
        return controller_interface::CallbackReturn::ERROR;
    }
    return controller_interface::CallbackReturn::SUCCESS;
}

void RLSimController::Reset()
{
    rl_init_done = false;
    InitJointNum(joints_.size());
    InitOutputs();
    InitControl();
    control.current_keyboard = control.last_keyboard = Input::Keyboard::None;
    control.current_gamepad = Input::Gamepad::None;
    control.mode = 0;
    motiontime = 0;
    episode_length_buf = 0;
    output_dof_pos_queue.clear();
    output_dof_vel_queue.clear();
    output_dof_tau_queue.clear();
    next_control_ = next_policy_ = last_time_ = -1.0;
    blend_start_ = -1.0;
    applied_pd_.assign(joints_.size(), {});
    start_pd_ = applied_pd_;
    std::lock_guard<std::mutex> lock(input_mutex_);
    keys_.clear();
    velocity_pending_ = false;
}

void RLSimController::ResetFSM()
{
    // Building the FSM resets it to the initial (passive) state, so it must only
    // happen on activation, not on every runtime reset.
    const auto factory = FSMManager::GetInstance().CreateFSM(robot_name, static_cast<RL*>(this));
    if (!factory) throw std::runtime_error("No FSM registered for " + robot_name);
    fsm = *factory;
}

controller_interface::InterfaceConfiguration RLSimController::command_interface_configuration() const
{
    controller_interface::InterfaceConfiguration config;
    config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
    for (const auto& joint : joints_) config.names.push_back(joint + "/effort");
    return config;
}

controller_interface::InterfaceConfiguration RLSimController::state_interface_configuration() const
{
    controller_interface::InterfaceConfiguration config;
    config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
    for (const auto& joint : joints_)
        for (const auto* field : {"position", "velocity", "effort"})
            config.names.push_back(joint + "/" + field);
    for (const auto& field : imu_interfaces) config.names.push_back(imu_name_ + "/" + field);
    return config;
}

controller_interface::CallbackReturn RLSimController::on_activate(const rclcpp_lifecycle::State&)
{
    try {
        // Never assume loaned interfaces arrive in configuration order.
        state_indices_.clear();
        command_indices_.clear();
        for (const auto& name : state_interface_configuration().names) {
            const auto it = std::find_if(state_interfaces_.begin(), state_interfaces_.end(),
                [&name](const auto& interface) { return interface.get_name() == name; });
            if (it == state_interfaces_.end()) throw std::runtime_error("Missing state interface: " + name);
            state_indices_.push_back(std::distance(state_interfaces_.begin(), it));
        }
        for (const auto& name : command_interface_configuration().names) {
            const auto it = std::find_if(command_interfaces_.begin(), command_interfaces_.end(),
                [&name](const auto& interface) { return interface.get_name() == name; });
            if (it == command_interfaces_.end()) throw std::runtime_error("Missing command interface: " + name);
            command_indices_.push_back(std::distance(command_interfaces_.begin(), it));
        }
        Reset();
        ResetFSM();
        ZeroEffort();
    } catch (const std::exception& e) {
        RCLCPP_ERROR(get_node()->get_logger(), "%s", e.what());
        return controller_interface::CallbackReturn::ERROR;
    }
    return controller_interface::CallbackReturn::SUCCESS;
}

void RLSimController::ZeroEffort()
{
    for (auto& interface : command_interfaces_) interface.set_value(0.0);
}

controller_interface::CallbackReturn RLSimController::on_deactivate(const rclcpp_lifecycle::State&)
{
    ZeroEffort();
    rl_init_done = false;
    return controller_interface::CallbackReturn::SUCCESS;
}

void RLSimController::GetState(RobotState<float>* state)
{
    auto value = [this](size_t i) { return state_interfaces_[state_indices_[i]].get_value(); };
    for (size_t i = 0; i < joints_.size(); ++i) {
        state->motor_state.q[i] = value(3 * i);
        state->motor_state.dq[i] = value(3 * i + 1);
        state->motor_state.tau_est[i] = value(3 * i + 2);
    }
    const size_t offset = joints_.size() * 3;
    for (size_t i = 0; i < 4; ++i) state->imu.quaternion[i] = value(offset + i);
    for (size_t i = 0; i < 3; ++i) {
        state->imu.gyroscope[i] = value(offset + 4 + i);
        state->imu.accelerometer[i] = value(offset + 7 + i);
    }
}

void RLSimController::SetCommand(const RobotCommand<float>* command)
{
    const auto limits = params.Get<std::vector<float>>("torque_limits");
    if (limits.size() != joints_.size()) throw std::runtime_error("Invalid torque_limits size");
    double weight = 1.0;
    if (blend_start_ >= 0.0) {
        const double t = std::clamp((last_time_ - blend_start_) / 0.25, 0.0, 1.0);
        weight = t * t * (3.0 - 2.0 * t);
        if (t >= 1.0) blend_start_ = -1.0;
    }
    const auto& cmd = command->motor_command;
    for (size_t i = 0; i < joints_.size(); ++i) {
        // 混合两套 PD 对当前状态的响应，避免冻结旧力矩或让被动模式的零目标参与位置插值。
        auto& pd = applied_pd_[i];
        const auto& start = start_pd_[i];
        const double bias = cmd.tau[i] + double(cmd.kp[i]) * cmd.q[i] + double(cmd.kd[i]) * cmd.dq[i];
        pd.kp = (1 - weight) * start.kp + weight * cmd.kp[i];
        pd.kd = (1 - weight) * start.kd + weight * cmd.kd[i];
        pd.bias = (1 - weight) * start.bias + weight * bias;
        const double effort = pd.bias - pd.kp * robot_state.motor_state.q[i] - pd.kd * robot_state.motor_state.dq[i];
        if (!std::isfinite(effort)) throw std::runtime_error("Non-finite effort for " + joints_[i]);
        command_interfaces_[command_indices_[i]].set_value(std::clamp(effort, -double(limits[i]), double(limits[i])));
    }
}

controller_interface::return_type RLSimController::update(const rclcpp::Time& stamp, const rclcpp::Duration&)
{
    try {
        const double time = stamp.seconds();
        if (last_time_ >= 0.0 && time < last_time_) {
            // A backwards stamp means the simulation clock is not single-sourced
            // (typically a second mujoco/ros2_control instance still publishing
            // /clock and /joint_states). Drop out of the policy instead of
            // rebuilding the FSM, so the log points at the real problem once.
            RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 2000,
                "Simulation clock went backwards (%.3f -> %.3f); returning to passive. Check for a "
                "second /clock or /joint_states publisher (duplicate simulation instance).",
                last_time_, time);
            Reset();
            fsm.RequestStateChange("RLFSMStatePassive");
        }
        last_time_ = time;
        GetState(&robot_state);
        for (const auto& interface : state_interfaces_)
            if (!std::isfinite(interface.get_value())) throw std::runtime_error("Non-finite robot state");
        if (next_control_ < 0.0) next_control_ = next_policy_ = time;
        // YAML dt is a float; tolerate its rounding when comparing to the ROS clock.
        if (time + 1e-7 >= next_control_) {
            {
                std::lock_guard<std::mutex> lock(input_mutex_);
                if (velocity_pending_) {
                    control.x = velocity_.linear.x;
                    control.y = velocity_.linear.y;
                    control.yaw = velocity_.angular.z;
                    velocity_pending_ = false;
                }
                if (!keys_.empty()) {
                    control.SetKeyboard(keys_.front());
                    keys_.pop_front();
                }
            }
            if (robot_name == "dog_w1") elevation_.Read(get_node()->now(), lidar_elevation);
            if (residual_stones) stones_.Read(*this, get_node()->now());
            // 学生在终点停车后没有后续示范。参考进度到达停车段末尾时走原有站立过渡。
            if (robot_name == "dog_w1" && config_name == "stones" && rl_init_done &&
                !direct_stones && stones_progress >= 3.18f && control.current_keyboard == Input::Keyboard::None)
                control.SetKeyboard(Input::Keyboard::Num0);
            const auto* previous = fsm.current_state_.get();
            const bool switching = robot_name == "dog_w1" && rl_init_done &&
                control.current_keyboard >= Input::Keyboard::Num1 && control.current_keyboard <= Input::Keyboard::Num9;
            if (switching) {
                // 普通 HIM 可延续历史，梅花桩使用独立的电机步历史。
                const auto previous_policy = config_name;
                auto history = history_obs_buf;
                auto actions = obs.actions;
                StateController(&robot_state, &robot_command);
                if (rl_init_done && config_name != previous_policy) {
                    if (previous_policy == "stones" || config_name == "stones") {
                        history_obs.clear();
                    } else {
                        history_obs_buf = std::move(history);
                        obs.actions = std::move(actions);
                    }
                    start_pd_ = applied_pd_;
                    blend_start_ = config_name == "stones" && rl_init_done ? -1.0 : time;
                }
            } else {
                StateController(&robot_state, &robot_command);
            }
            if (robot_name == "dog_w1" && previous != fsm.current_state_.get()) {
                history_obs.clear();
                const auto& state = fsm.current_state_->GetStateName();
                if (state == "RLFSMStateGetUp" || rl_init_done) {
                    start_pd_ = applied_pd_;
                    blend_start_ = config_name == "stones" && rl_init_done ? -1.0 : time;
                } else {
                    blend_start_ = -1.0;
                }
            }
            // 切换时清除上一策略的指令，等待新的 W 或 cmd_vel。
            if (robot_name == "dog_w1" && config_name == "stones" && rl_init_done &&
                episode_length_buf == 0 && control.current_keyboard == Input::Keyboard::Num5)
                control.setVel(0.f, 0.f, 0.f);
            if (rl_init_done)
                RCLCPP_INFO_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(), 500,
                    "RL Controller [%s] x:%.2f y:%.2f yaw:%.2f",
                    config_name.c_str(), control.x, control.y, control.yaw);
            control.current_keyboard = control.last_keyboard = Input::Keyboard::None;
            control.current_gamepad = Input::Gamepad::None;
            next_control_ += control_dt_;
            if (next_control_ <= time) next_control_ = time + control_dt_;
            if (robot_name == "dog_w1" && config_name == "stones" && rl_init_done) {
                RunModel();
                next_policy_ = next_control_;
            } else if (time + 1e-7 >= next_policy_) {
                RunModel();
                next_policy_ += policy_dt_;
                if (next_policy_ <= time) next_policy_ = time + policy_dt_;
            }
        }
        // Refresh PD against the latest state on every controller-manager update.
        SetCommand(&robot_command);
    } catch (const std::exception& e) {
        ZeroEffort();
        RCLCPP_ERROR(get_node()->get_logger(), "RL control failed: %s", e.what());
        return controller_interface::return_type::ERROR;
    }
    return controller_interface::return_type::OK;
}

void RLSimController::RunModel()
{
    if (this->rl_init_done && simulation_running)
    {
        const bool stones = robot_name == "dog_w1" && config_name == "stones";
        if (stones && residual_stones) {
            stones_.Run(*this);
            return;
        }
        const bool stopped = std::abs(control.x) <= .05f && std::abs(control.y) <= .05f && std::abs(control.yaw) <= .05f;
        if (stones && stopped) {
            auto& cmd = robot_command.motor_command;
            if (episode_length_buf == 0) {
                cmd.q = params.Get<std::vector<float>>("default_dof_pos");
                cmd.kp = params.Get<std::vector<float>>("fixed_kp");
                cmd.kd = params.Get<std::vector<float>>("fixed_kd");
                std::fill(cmd.tau.begin(), cmd.tau.end(), 0.f);
            }
            std::fill(cmd.dq.begin(), cmd.dq.end(), 0.f);
            return;
        }
        // 仅仿真使用训练时的腿部位置增益和轮速增益，实机配置保持不变。
        if (robot_name == "dog_w1" && config_name == "stones" && episode_length_buf == 0) {
            auto kp = params.Get<std::vector<float>>("rl_kp");
            auto kd = params.Get<std::vector<float>>("rl_kd");
            std::fill_n(kp.begin(), 12, 25.f);
            std::fill(kd.begin() + 12, kd.end(), .8f);
            params.config_node["rl_kp"] = kp;
            params.config_node["rl_kd"] = kd;
        }
        this->episode_length_buf += 1;
        this->obs.ang_vel = this->robot_state.imu.gyroscope;
        const bool approach = stones && control.x > .05f && std::abs(control.y) < .1f && std::abs(control.yaw) < .1f;
        obs.commands = {approach ? .39f : control.x, control.y, control.yaw};
        this->obs.base_quat = this->robot_state.imu.quaternion;
        this->obs.dof_pos = this->robot_state.motor_state.q;
        this->obs.dof_vel = this->robot_state.motor_state.dq;

        this->obs.actions = this->Forward();
        this->ComputeOutput(this->obs.actions, this->output_dof_pos, this->output_dof_vel, this->output_dof_tau);

        if (!this->output_dof_pos.empty())
        {
            output_dof_pos_queue.push(this->output_dof_pos);
        }
        if (!this->output_dof_vel.empty())
        {
            output_dof_vel_queue.push(this->output_dof_vel);
        }
        if (robot_name == "dog_w1" && config_name == "stones" && !residual_stones) {
            // 反馈策略在本电机步写入目标，不能额外延迟一帧。
            static_cast<RLFSMState&>(*fsm.current_state_).RLControl();
        } else if (!this->output_dof_tau.empty())
        {
            output_dof_tau_queue.push(this->output_dof_tau);
        }

        // this->TorqueProtect(this->output_dof_tau);
        // this->AttitudeProtect(this->robot_state.imu.quaternion, 75.0f, 75.0f);

    }
}

std::vector<float> RLSimController::Forward()
{
    std::unique_lock<std::mutex> lock(this->model_mutex, std::try_to_lock);

    // If model is being reinitialized, return previous actions to avoid blocking
    if (!lock.owns_lock())
    {
        std::cout << LOGGER::WARNING << "Model is being reinitialized, using previous actions" << std::endl;
        return this->obs.actions;
    }

    if (gait_clock.AdvancesBeforeObservation()) UpdateGaitClock();
    std::vector<float> clamped_obs = this->ComputeObservation();

    std::vector<float> actions;
    if (this->params.Get<std::vector<int>>("observations_history").size() != 0)
    {
        // 首帧已读到仿真实际姿态，覆盖 InitRL 预填的默认姿态。
        if (robot_name == "dog_w1" && config_name == "stones" && !residual_stones) {
            UpdateStonesFeedback(clamped_obs);
        } else {
            if (robot_name == "dog_w1" && history_obs.empty())
                history_obs_buf.reset({0}, clamped_obs);
            else
                history_obs_buf.insert(clamped_obs);
            history_obs = history_obs_buf.get_obs_vec(params.Get<std::vector<int>>("observations_history"));
        }
        actions = ForwardHistory(history_obs);
        if (history_pub_ && history_pub_->get_subscription_count() > 0)
        {
            std_msgs::msg::Float32MultiArray history;
            if (config_name == "stones" && !residual_stones) {
                history.layout.dim.resize(1);
                history.layout.dim[0].label = "stones_unified_v1";
                history.layout.dim[0].size = history.layout.dim[0].stride = 708;
            }
            history.data = history_obs;
            history_pub_->publish(history);
        }
    }
    else
    {
        actions = this->model->forward({clamped_obs});
    }

    // Advance the gait clock once per control step, after this step's
    // observation has been consumed, so the next observation carries it.
    if (!gait_clock.AdvancesBeforeObservation()) this->UpdateGaitClock();

    if (!this->params.Get<std::vector<float>>("clip_actions_upper").empty() && !this->params.Get<std::vector<float>>("clip_actions_lower").empty())
    {
        return clamp(actions, this->params.Get<std::vector<float>>("clip_actions_lower"), this->params.Get<std::vector<float>>("clip_actions_upper"));
    }
    else
    {
        return actions;
    }
}


} // namespace rl_sar

PLUGINLIB_EXPORT_CLASS(rl_sar::RLSimController, controller_interface::ControllerInterface)
