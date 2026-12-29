#pragma once
#include "rl_sdk.hpp"
#include <mujoco/mujoco.h>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <array>
#include <mutex>

// 两端共用一个控制周期。模型只给出残差，电机目标由 Run 合成；换步和支撑只按里程与运动学计算。
class DogW1Stones
{
    using Odom = nav_msgs::msg::Odometry;
    using Clock = std::chrono::steady_clock;
    rclcpp::Subscription<Odom>::SharedPtr odom_sub_;
    std::mutex mutex_;
    Odom::ConstSharedPtr odom_;
    Clock::time_point pose_received_;
    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model_{nullptr, mj_deleteModel};
    std::unique_ptr<mjData, decltype(&mj_deleteData)> data_{nullptr, mj_deleteData};
    int feet_[4], joints_[16];
    double travel_ = 0., shift_x_ = 0., shift_y_ = 0.;
    bool gap_frame_ = false, sim_ = false, active_ = false, parked_ = false;
    int step_ = 0, settled_ = 0, stalled_ = 0;
    std::array<float, 12> hold_{};
    std::vector<float> scale_, kp_, kd_;
public:
    void Init(RL& rl, bool sim, bool gap_frame=false);
    void UpdatePose(RL& rl, const Odom& odom, double age=0.);
    template<class Node>
    void Subscribe(const std::shared_ptr<Node>& node, RL& rl, bool sim, bool gap_frame=false)
    {
        Init(rl, sim, gap_frame);
        auto qos = rclcpp::SensorDataQoS().keep_last(1);
        odom_sub_ = node->template create_subscription<Odom>(
            sim ? "/simulator/floating_base_state" : (gap_frame ? "/dog_w1/gap_odom" : "/dog_w1/stones_odom"), qos,
            [this](Odom::ConstSharedPtr msg) {
                std::lock_guard<std::mutex> lock(mutex_);
                odom_ = msg;
                pose_received_ = Clock::now();
            });
    }
    void Read(RL& rl, const rclcpp::Time& now);
    void Run(RL& rl);
};
