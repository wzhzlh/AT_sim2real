#pragma once
#include "rl_sdk.hpp"
#include <mujoco/mujoco.h>
#include <nav_msgs/msg/odometry.hpp>
#include <robot_msgs/msg/stones_elevation.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <rclcpp/rclcpp.hpp>
#include <array>
#include <mutex>

// 两端共用一个控制周期。模型只给出残差，电机目标由 Run 合成。
class DogW1Stones
{
    using Odom = nav_msgs::msg::Odometry;
    using Forces = std_msgs::msg::Float32MultiArray;
    using Image = robot_msgs::msg::StonesElevation;
    using Clock = std::chrono::steady_clock;
    rclcpp::Subscription<Odom>::SharedPtr odom_sub_;
    rclcpp::Subscription<Forces>::SharedPtr force_sub_;
    rclcpp::Subscription<Image>::SharedPtr grid_sub_;
    std::mutex mutex_;
    Odom::ConstSharedPtr odom_;
    Image::ConstSharedPtr grid_;
    Forces::ConstSharedPtr forces_;
    Clock::time_point load_received_, pose_received_, grid_received_;
    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model_{nullptr, mj_deleteModel};
    std::unique_ptr<mjData, decltype(&mj_deleteData)> data_{nullptr, mj_deleteData};
    int feet_[4], joints_[16], lidar_;
    double load_[4]{}, travel_ = 0., start_ = 0.;
    bool sim_ = false, active_ = false, air_ = false, parked_ = false;
    int step_ = 0, stable_ = 0, settled_ = 0, stalled_ = 0;
    std::array<float, 12> hold_{};
    std::vector<float> scale_, kp_, kd_;
    void Init(RL& rl);
public:
    template<class Node>
    void Subscribe(const std::shared_ptr<Node>& node, RL& rl, bool sim)
    {
        sim_ = sim;
        Init(rl);
        auto qos = rclcpp::SensorDataQoS().keep_last(1);
        odom_sub_ = node->template create_subscription<Odom>(
            sim ? "/simulator/floating_base_state" : "/dog_w1/stones_odom", qos,
            [this](Odom::ConstSharedPtr msg) {
                std::lock_guard<std::mutex> lock(mutex_);
                odom_ = msg;
                pose_received_ = Clock::now();
            });
        grid_sub_ = node->template create_subscription<Image>("/dog_w1/stones_elevation", qos,
            [this](Image::ConstSharedPtr msg) {
                std::lock_guard<std::mutex> lock(mutex_);
                grid_ = msg;
                grid_received_ = Clock::now();
            });
        if (!sim) force_sub_ = node->template create_subscription<Forces>("/dog_w1/wheel_loads", qos,
            [this](Forces::ConstSharedPtr msg) {
                std::lock_guard<std::mutex> lock(mutex_);
                forces_ = msg;
                load_received_ = Clock::now();
            });
    }
    void Read(RL& rl, const rclcpp::Time& now);
    void Run(RL& rl);
};
