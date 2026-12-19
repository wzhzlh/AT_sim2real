// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "rl_sdk.hpp"
#include "dog_w1_elevation.hpp"
#include "dog_w1_stones.hpp"
#include <std_msgs/msg/float32_multi_array.hpp>
#include "loop.hpp"
#include "leg_driver/leg_driver.hpp"
#include "imu_driver/imu_driver.hpp"
#include <rclcpp/rclcpp.hpp>
#include <robot_msgs/msg/cmd.hpp>
#include <memory>

class RLRealDogW1 : public RL
{
public:
    explicit RLRealDogW1(const rclcpp::Node::SharedPtr& node);
    ~RLRealDogW1();
private:
    DogW1Elevation elevation_;
    DogW1Stones stones_;
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr history_pub_;
    std::vector<float> Forward() override;
    void GetState(RobotState<float>*) override;
    void SetCommand(const RobotCommand<float>*) override;
    void Tick();
    void RunModel();
    void StopHardware();
    rclcpp::Node::SharedPtr node_;
    std::unique_ptr<LegDriver> leg_driver_;
    std::unique_ptr<IMUDriver> imu_driver_;
    rclcpp::Subscription<robot_msgs::msg::Cmd>::SharedPtr remote_sub_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::TimerBase::SharedPtr loop_command_;
    robot_msgs::msg::Cmd remote_;
    std::vector<int64_t> hardware_legs_;
    bool motor_ready_ = false;
    bool state_ready_ = false;
    bool remote_pending_ = false;
    bool had_motor_state_ = false;
    int policy_tick_ = 0;
    float wheel_velocity_limit_ = 30.0f;
    double remote_timeout_ = 0.5;
    std::chrono::steady_clock::time_point remote_time_;
};
