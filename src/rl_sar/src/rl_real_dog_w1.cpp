#include <unistd.h>
// SPDX-License-Identifier: Apache-2.0
#include "rl_real_dog_w1.hpp"
#include "dog_w1_hardware.hpp"
#include "fsm_dog_w1.hpp"
#include <cmath>

RLRealDogW1::RLRealDogW1(const rclcpp::Node::SharedPtr& node) : node_(node)
{
    robot_name = "dog_w1";
    ang_vel_axis = "body";
    ReadYaml(robot_name, "base.yaml");
    direct_stones = node_->declare_parameter<bool>("direct_stones", false);
    hardware_legs_ = node_->declare_parameter<std::vector<int64_t>>("hardware_leg_order", {0,1,2,3});
    dog_w1_hardware::ValidateMapping(hardware_legs_);
    wheel_velocity_limit_ = node_->declare_parameter<double>("wheel_velocity_limit", 30.0);
    remote_timeout_ = node_->declare_parameter<double>("remote_timeout", 0.5);
    const auto imu_source = node_->declare_parameter<std::string>("imu_source", "serial");
    if (imu_source != "serial" && imu_source != "leg")
        throw std::runtime_error("imu_source must be serial (atdog2) or leg (atdog)");
    if (!std::isfinite(wheel_velocity_limit_) || wheel_velocity_limit_ <= 0 ||
        !std::isfinite(remote_timeout_) || remote_timeout_ <= 0)
        throw std::runtime_error("wheel_velocity_limit and remote_timeout must be positive");
    InitJointNum(16);
    InitOutputs();
    InitControl();
    const auto factory = FSMManager::GetInstance().CreateFSM(robot_name, this);
    if (!factory) throw std::runtime_error("Missing dog_w1 FSM");
    fsm = *factory;
    // Validate the deployed 354->16 model before opening any hardware.
    InitRL("dog_w1/robot_lab");
    rl_init_done = false;
    if (imu_source == "serial") imu_driver_ = std::make_unique<IMUDriver>();
    leg_driver_ = std::make_unique<LegDriver>();
    leg_driver_->set_motor_error_callback([](uint16_t error) {
        std::cerr << "dog_w1 motor error: " << error << std::endl;
        rclcpp::shutdown();
    });
    elevation_.Subscribe(node_);
    residual_stones = direct_stones && node_->declare_parameter<bool>("stones_residual", false);
    if (residual_stones) stones_.Subscribe(node_, *this, false);
    history_pub_ = node_->create_publisher<std_msgs::msg::Float32MultiArray>(
        "/dog_w1/policy_history", rclcpp::SensorDataQoS().keep_last(1));
    remote_sub_ = node_->create_subscription<robot_msgs::msg::Cmd>("robot_move_cmd", 1,
        [this](robot_msgs::msg::Cmd::ConstSharedPtr msg) {
            if (msg->mode < 0 || msg->mode > 2 || !std::isfinite(msg->vx) ||
                !std::isfinite(msg->vy) || !std::isfinite(msg->vz)) return;
            remote_ = *msg;
            remote_pending_ = true;
            remote_time_ = std::chrono::steady_clock::now();
        });
    leg_driver_->enable_control(true);
    // 与 Tick 共用单线程执行器，避免按键写入与清空并发。
    if (isatty(STDIN_FILENO)) {
        loop_command_ = node_->create_wall_timer(std::chrono::milliseconds(50),
            [this] { KeyboardInterface(); });
    }
    timer_ = node_->create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(params.Get<float>("dt"))),
        [this] { Tick(); });
    RCLCPP_INFO(node_->get_logger(),
        "dog_w1 real: 0 stand, 1 walk, 2 sand, 3 bridge, 4 gap, 5 stones, 6 tires, 7 wall, 8 slope, 9 bar, K check, L down, P passive, W/S/A/D/Q/E velocity, space zero; waiting for motor + IMU state");
}

RLRealDogW1::~RLRealDogW1()
{
    if (loop_command_) loop_command_->cancel();
    if (timer_) timer_->cancel();
    StopHardware();
}

void RLRealDogW1::StopHardware()
{
    if (!leg_driver_) return;
    std::array<LegTarget_t,4> damping{};
    auto kd = params.Get<std::vector<float>>("safety_kd");
    for (int leg_id = 0; leg_id < 4; ++leg_id) {
        for (int j = 0; j < 3; ++j)
            damping[leg_id].joint[j].kd = kd[leg_id * 3 + j];
        damping[leg_id].wheel.kd = kd[12 + leg_id];
    }
    leg_driver_->set_leg_target(damping);
    leg_driver_->enable_control(false);
}

void RLRealDogW1::GetState(RobotState<float>* state)
{
    state_ready_ = false;
    motor_ready_ = false;
    std::array<LegState_t,4> legs{};
    if (!leg_driver_->get_leg_state(legs)) return;
    dog_w1_hardware::Read(legs, hardware_legs_, *state);
    for (const auto* values : {&state->motor_state.q, &state->motor_state.dq, &state->motor_state.tau_est})
        for (float value : *values) if (!std::isfinite(value)) return;
    motor_ready_ = true;

    if (imu_driver_) {
        Eigen::Vector3d angular, acceleration;
        Eigen::Quaterniond rotation;
        if (!imu_driver_->get_imu_state(angular, acceleration, rotation)) return;
        state->imu.quaternion = {float(rotation.w()), float(rotation.x()), float(rotation.y()), float(rotation.z())};
        state->imu.gyroscope = {float(angular.x()), float(angular.y()), float(angular.z())};
        state->imu.accelerometer = {float(acceleration.x()), float(acceleration.y()), float(acceleration.z())};
    } else {
        std::array<float,4> q{};
        std::array<float,3> w{};
        if (!leg_driver_->get_imu_state(q,w)) return;
        state->imu.quaternion.assign(q.begin(),q.end());
        state->imu.gyroscope.assign(w.begin(),w.end());
    }
    for (const auto* values : {&state->imu.quaternion, &state->imu.gyroscope})
        for (float value : *values) if (!std::isfinite(value)) return;
    float norm = 0.0f;
    for (float v : state->imu.quaternion) norm += v*v;
    if (norm < 0.5f || norm > 1.5f) return;
    for (float& v : state->imu.quaternion) v /= std::sqrt(norm);
    state_ready_ = true;
}

void RLRealDogW1::SetCommand(const RobotCommand<float>* command)
{
    const auto target = dog_w1_hardware::Write(*command, hardware_legs_, wheel_velocity_limit_);
    const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
    if (!leg_driver_->set_leg_target(target, static_cast<uint32_t>(ms)))
        throw std::runtime_error("dog_w1 hardware command send failed");
}

void RLRealDogW1::Tick()
{
    try {
        GetState(&robot_state);
        if (motor_ready_) {
            had_motor_state_ = true;
        } else if (had_motor_state_) {
            throw std::runtime_error("dog_w1 motor feedback lost");
        }
        // Keep the state machine running so keyboard/remote commands take effect
        // immediately. Output gating is split below: position control needs only
        // motor feedback, while policy inference also needs IMU data.
        const auto now = std::chrono::steady_clock::now();
        if (remote_pending_) {
            // Match atdog2: mode=0 keyboard, mode=1 stand, mode=2 locomotion.
            if (remote_.mode == 1) control.SetKeyboard(Input::Keyboard::Num0);
            if (remote_.mode == 2) control.SetKeyboard(Input::Keyboard::Num1);
            remote_pending_ = false;
        }
        if (remote_.mode != 0) {
            if (std::chrono::duration<double>(now-remote_time_).count() < remote_timeout_) {
                control.setVel(std::clamp(remote_.vx,-2.5f,2.5f), std::clamp(remote_.vy,-1.0f,1.0f),
                               std::clamp(remote_.vz,-2.5f,2.5f));
            } else {
                control.setVel(0,0,0);
            }
        }
        elevation_.Read(node_->now(), lidar_elevation);
        if (residual_stones) stones_.Read(*this, node_->now());
        StateController(&robot_state, &robot_command);
        control.current_keyboard = control.last_keyboard = Input::Keyboard::None;
        control.current_gamepad = Input::Gamepad::None;
        // Position-control states (passive/get-up/get-down) only need motor feedback.
        // Policy inference additionally needs IMU data.
        if (!motor_ready_) {
            policy_tick_ = 0;
            // Firmware waits for the first valid USB command before it starts
            // publishing motor state (PA15 is pulled high by default). Send a
            // safe damping frame to break that startup deadlock.
            std::array<LegTarget_t,4> damping{};
            auto kd = params.Get<std::vector<float>>("safety_kd");
            for (int leg_id = 0; leg_id < 4; ++leg_id) {
                for (int j = 0; j < 3; ++j)
                    damping[leg_id].joint[j].kd = kd[leg_id * 3 + j];
                damping[leg_id].wheel.kd = kd[12 + leg_id];
            }
            leg_driver_->set_leg_target(damping);
            return;
        }
        const bool policy_active = fsm.current_state_ &&
            fsm.current_state_->GetStateName() == "RLFSMStateRLLocomotion";
        if (policy_active && !state_ready_) {
            RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                "dog_w1 policy waiting for IMU feedback");
            policy_tick_ = 0;
        } else if (policy_active && rl_init_done && (config_name == "stones" || policy_tick_++ % params.Get<int>("decimation") == 0)) {
            RunModel();
        } else if (!rl_init_done) {
            policy_tick_ = 0;
        }
        SetCommand(&robot_command);
    } catch (const std::exception& e) {
        RCLCPP_ERROR(node_->get_logger(), "%s", e.what());
        StopHardware();
        timer_->cancel();
        rclcpp::shutdown();
    }
}

void RLRealDogW1::RunModel()
{
    if (residual_stones && config_name == "stones") {
        AttitudeProtect(robot_state.imu.quaternion, 75.f, 75.f);
        stones_.Run(*this);
        return;
    }
    ++episode_length_buf;
    obs.ang_vel = robot_state.imu.gyroscope;
    obs.base_quat = robot_state.imu.quaternion;
    obs.dof_pos = robot_state.motor_state.q;
    obs.dof_vel = robot_state.motor_state.dq;
    obs.commands = {control.x,control.y,control.yaw};
    if (config_name == "stones" && control.x > .05f && std::abs(control.y) < .1f && std::abs(control.yaw) < .1f)
        obs.commands[0] = .39f;
    AttitudeProtect(robot_state.imu.quaternion,75.0f,75.0f);
    obs.actions = Forward();
    for (float value : obs.actions)
        if (!std::isfinite(value)) throw std::runtime_error("Non-finite policy action");
    if (obs.actions.size()!=16) throw std::runtime_error("dog_w1 model must output 16 actions");
    ComputeOutput(obs.actions, output_dof_pos, output_dof_vel, output_dof_tau);
    output_dof_pos_queue.push(output_dof_pos);
    output_dof_vel_queue.push(output_dof_vel);
    if (config_name == "stones") static_cast<RLFSMState&>(*fsm.current_state_).RLControl();
    // FSM consumes position and velocity targets; firmware computes leg PD.
}

std::vector<float> RLRealDogW1::Forward()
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



int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    int result = 0;
    try {
        auto node = std::make_shared<rclcpp::Node>("dog_w1_controller_node");
        RLRealDogW1 controller(node);
        rclcpp::spin(node);
    } catch (const std::exception& e) {
        std::cerr << "dog_w1 deployment failed: " << e.what() << std::endl;
        result = 1;
    }
    if (rclcpp::ok()) rclcpp::shutdown();
    return result;
}
