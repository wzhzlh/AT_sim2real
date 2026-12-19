// SPDX-License-Identifier: Apache-2.0
#pragma once

#include "rl_sdk.hpp"
#include "dog_w1_elevation.hpp"
#include "dog_w1_stones.hpp"
#include <std_msgs/msg/float32_multi_array.hpp>
#include "controller_interface/controller_interface.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "std_msgs/msg/string.hpp"
#include <deque>
#include <mutex>

namespace rl_sar
{
// The controller manager owns the control clock. No independent physics or policy threads.
class RLSimController : public controller_interface::ControllerInterface, public RL
{
public:
    controller_interface::CallbackReturn on_init() override;
    controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State&) override;
    controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State&) override;
    controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State&) override;
    controller_interface::InterfaceConfiguration command_interface_configuration() const override;
    controller_interface::InterfaceConfiguration state_interface_configuration() const override;
    controller_interface::return_type update(const rclcpp::Time&, const rclcpp::Duration&) override;

private:
    DogW1Elevation elevation_;
    DogW1Stones stones_;
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr history_pub_;
    std::vector<float> Forward() override;
    void GetState(RobotState<float>*) override;
    void SetCommand(const RobotCommand<float>*) override;
    void RunModel();
    void ZeroEffort();
    void Reset();      // runtime state only; keeps the FSM across clock glitches
    void ResetFSM();   // (re)build the state machine, once per activation
    std::vector<std::string> joints_;
    std::string imu_name_;
    std::vector<size_t> state_indices_, command_indices_;
    double control_dt_ = 0.0, policy_dt_ = 0.0;
    double next_control_ = -1.0, next_policy_ = -1.0, last_time_ = -1.0;
    // 保存等效 PD 参数，切换中再次按键时从实际生效的控制律继续。
    struct JointPD { double kp, kd, bias; };
    std::vector<JointPD> applied_pd_, start_pd_;
    double blend_start_ = -1.0;
    std::mutex input_mutex_;
    std::deque<Input::Keyboard> keys_;
    geometry_msgs::msg::Twist velocity_;
    bool velocity_pending_ = false;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr velocity_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr keyboard_sub_;
};
}
