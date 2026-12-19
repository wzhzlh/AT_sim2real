// SPDX-License-Identifier: Apache-2.0
#include "rl_sim_ros2_control.hpp"
#include <gtest/gtest.h>
#include <algorithm>
#include <limits>
#include <cmath>

using controller_interface::CallbackReturn;
using controller_interface::return_type;

class SimControllerTest : public ::testing::Test
{
protected:
    static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
    static void TearDownTestSuite() { rclcpp::shutdown(); }
    virtual std::string RobotName() const { return "atdog3"; }
    void SetUp() override
    {
        ASSERT_EQ(controller.init("test_rl_sim"), return_type::OK);
        controller.get_node()->set_parameter(rclcpp::Parameter("robot_name", RobotName()));
        ASSERT_EQ(controller.on_configure(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
        state_names = controller.state_interface_configuration().names;
        const auto command_names = controller.command_interface_configuration().names;
        states.assign(state_names.size(), 0.0);
        efforts.assign(command_names.size(), 0.0);
        state_handles.reserve(states.size());
        command_handles.reserve(efforts.size());
        for (size_t i = 0; i < states.size(); ++i) {
            const auto split = state_names[i].rfind('/');
            state_handles.emplace_back(state_names[i].substr(0, split), state_names[i].substr(split + 1), &states[i]);
        }
        for (size_t i = 0; i < efforts.size(); ++i) {
            const auto split = command_names[i].rfind('/');
            command_handles.emplace_back(command_names[i].substr(0, split), command_names[i].substr(split + 1), &efforts[i]);
        }
        // Deliberately reverse the hardware's loaned interface order.
        std::vector<hardware_interface::LoanedStateInterface> loaned_states;
        std::vector<hardware_interface::LoanedCommandInterface> loaned_commands;
        for (auto it = state_handles.rbegin(); it != state_handles.rend(); ++it) loaned_states.emplace_back(*it);
        for (auto it = command_handles.rbegin(); it != command_handles.rend(); ++it) loaned_commands.emplace_back(*it);
        controller.assign_interfaces(std::move(loaned_commands), std::move(loaned_states));
        ASSERT_EQ(controller.on_activate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
        states[controller.params.Get<int>("num_of_dofs") * 3] = 1.0;
    }
    void TearDown() override { controller.release_interfaces(); }
    return_type Step(double seconds)
    {
        return controller.update(rclcpp::Time(static_cast<int64_t>(seconds * 1e9)), rclcpp::Duration::from_seconds(0.001));
    }
    std::vector<double> states, efforts;
    std::vector<std::string> state_names;
    std::vector<hardware_interface::StateInterface> state_handles;
    std::vector<hardware_interface::CommandInterface> command_handles;
    rl_sar::RLSimController controller;
};

TEST_F(SimControllerTest, ReadsNamedInterfacesAndRefreshesClampedPD)
{
    states[0] = 0.25;
    states[1] = 0.5;
    states[2] = 2.0;
    states[37] = 0.1;
    states[40] = 0.2;
    ASSERT_EQ(Step(1.0), return_type::OK);
    EXPECT_FLOAT_EQ(controller.robot_state.motor_state.q[0], 0.25);
    EXPECT_FLOAT_EQ(controller.robot_state.motor_state.tau_est[0], 2.0);
    EXPECT_FLOAT_EQ(controller.robot_state.imu.quaternion[0], 1.0);
    EXPECT_FLOAT_EQ(controller.robot_state.imu.quaternion[1], 0.1);
    EXPECT_FLOAT_EQ(controller.robot_state.imu.gyroscope[0], 0.2);
    EXPECT_DOUBLE_EQ(efforts[0], -4.0); // passive mode kd=8
    states[1] = 1.0;
    ASSERT_EQ(Step(1.001), return_type::OK); // before the next YAML dt
    EXPECT_DOUBLE_EQ(efforts[0], -8.0);
    states[1] = 100.0;
    ASSERT_EQ(Step(1.002), return_type::OK);
    EXPECT_DOUBLE_EQ(efforts[0], -23.5);
    ASSERT_EQ(controller.on_deactivate(rclcpp_lifecycle::State()), CallbackReturn::SUCCESS);
    for (auto effort : efforts) EXPECT_DOUBLE_EQ(effort, 0.0);
}

TEST_F(SimControllerTest, SimulationClockResetClearsPolicyAndCommands)
{
    ASSERT_EQ(Step(2.0), return_type::OK);
    controller.rl_init_done = true;
    controller.control.x = 1.0;
    controller.output_dof_pos_queue.push({1.0f});
    ASSERT_EQ(Step(0.0), return_type::OK);
    EXPECT_FALSE(controller.rl_init_done);
    EXPECT_FLOAT_EQ(controller.control.x, 0.0);
    EXPECT_TRUE(controller.output_dof_pos_queue.empty());
    EXPECT_EQ(controller.fsm.current_state_->GetStateName(), "RLFSMStatePassive");
}

TEST_F(SimControllerTest, NonFiniteStateZerosAllEfforts)
{
    states[1] = 1.0;
    ASSERT_EQ(Step(1.0), return_type::OK);
    states[1] = std::numeric_limits<double>::quiet_NaN();
    EXPECT_EQ(Step(1.005), return_type::ERROR);
    for (auto effort : efforts) EXPECT_DOUBLE_EQ(effort, 0.0);
}

TEST_F(SimControllerTest, LoadsExistingPolicyAndUsesSimulationTime)
{
    ASSERT_EQ(Step(1.0), return_type::OK);
    controller.fsm.RequestStateChange("RLFSMStateRLLocomotion");
    ASSERT_EQ(Step(1.005), return_type::OK);
    ASSERT_TRUE(controller.rl_init_done);
    ASSERT_NE(controller.model, nullptr);
    ASSERT_EQ(Step(1.020), return_type::OK);
    EXPECT_EQ(controller.obs.actions.size(), 12u);
    EXPECT_EQ(controller.episode_length_buf, 1);
    ASSERT_EQ(Step(1.021), return_type::OK);
    EXPECT_EQ(controller.episode_length_buf, 1);
    ASSERT_EQ(Step(1.040), return_type::OK);
    EXPECT_EQ(controller.episode_length_buf, 2);
    for (auto effort : efforts) EXPECT_TRUE(std::isfinite(effort));
}

class DogW1ControllerTest : public SimControllerTest
{
    std::string RobotName() const override { return "dog_w1"; }
};

TEST_F(DogW1ControllerTest, BlendsStandAndPolicyFromMeasuredState)
{
    states[0] = 0.2;
    states[1] = 0.4;
    ASSERT_EQ(Step(1.0), return_type::OK);
    const auto passive = efforts;
    controller.fsm.RequestStateChange("RLFSMStateGetUp");
    ASSERT_EQ(Step(1.005), return_type::OK);
    EXPECT_EQ(efforts, passive);
    for (int i = 2; i <= 220; ++i)
        ASSERT_EQ(Step(1.0 + i * 0.005), return_type::OK);
    const auto standing = efforts;
    EXPECT_NE(standing, passive);
    controller.fsm.RequestStateChange("RLFSMStateRLLocomotion");
    ASSERT_EQ(Step(2.105), return_type::OK);
    EXPECT_EQ(efforts, standing);
    ASSERT_EQ(Step(2.120), return_type::OK);
    ASSERT_EQ(controller.history_obs.size(), 354u);
    for (int i = 0; i < 5; ++i)
        EXPECT_TRUE(std::equal(controller.history_obs.begin(), controller.history_obs.begin() + 59,
                               controller.history_obs.begin() + (i + 1) * 59));
    ASSERT_EQ(Step(2.125), return_type::OK);
    for (size_t i = 0; i < efforts.size(); ++i)
        EXPECT_NEAR(efforts[i], standing[i], 1.0);
    controller.control.SetKeyboard(Input::Keyboard::P);
    ASSERT_EQ(Step(2.130), return_type::OK);
    ASSERT_EQ(Step(2.135), return_type::OK);
    EXPECT_EQ(efforts, passive);
}

TEST_F(DogW1ControllerTest, SwitchesBetweenHimAndDirectStudent)
{
    ASSERT_EQ(Step(1.0), return_type::OK);
    controller.fsm.RequestStateChange("RLFSMStateRLLocomotion");
    ASSERT_EQ(Step(1.005), return_type::OK);
    controller.control.SetKeyboard(Input::Keyboard::Num5);
    ASSERT_EQ(Step(1.010), return_type::OK);
    EXPECT_EQ(controller.config_name, "robot_lab");

    auto node = controller.get_node();
    auto pub = node->create_publisher<sensor_msgs::msg::Image>(
        "/dog_w1/lidar_elevation", rclcpp::SensorDataQoS());
    pub->on_activate();
    sensor_msgs::msg::Image image;
    image.header.frame_id = "mid360_yaw";
    image.encoding = "32FC2";
    image.height = 48;
    image.width = 48;
    image.step = 384;
    image.data.resize(18432);
    for (int i = 0; i < 48 * 48; ++i) {
        // 模拟起点平台、低地和左右错开的前两桩。
        const int x = i / 48, y = i % 48;
        const bool high = (x < 27 && y >= 12 && y < 36) ||
                          (x >= 29 && x < 33 && y >= 18 && y < 22) ||
                          (x >= 35 && x < 39 && y >= 26 && y < 30);
        const float cell[] = {high ? -.52f : -.72f, 1.f};
        std::memcpy(image.data.data() + 8*i, cell, 8);
    }
    for (int i = 0; i < 50 && controller.lidar_elevation.empty(); ++i) {
        image.header.stamp = node->now();
        pub->publish(image);
        rclcpp::sleep_for(std::chrono::milliseconds(5));
        rclcpp::spin_some(node->get_node_base_interface());
        ASSERT_EQ(Step(1.02 + 0.005 * i), return_type::OK);
    }
    ASSERT_EQ(controller.lidar_elevation.size(), 4608u);
    controller.control.x = .3f;
    controller.control.SetKeyboard(Input::Keyboard::Num5);
    ASSERT_EQ(Step(1.30), return_type::OK);
    // 仓库自带的旧学生与倒装雷达几何不兼容，切换应被拒绝。
    const auto metadata = std::filesystem::path(POLICY_DIR) / "dog_w1" /
        "stones" / "metadata.yaml";
    if (std::filesystem::exists(metadata) &&
        YAML::LoadFile(metadata.string())["grid"]["frame"].as<std::string>() != "mid360_yaw") {
        EXPECT_EQ(controller.config_name, "robot_lab");
        return;
    }
    ASSERT_TRUE(controller.rl_init_done);
    EXPECT_EQ(controller.config_name, "stones");
    EXPECT_EQ(controller.episode_length_buf, 0);
    EXPECT_FLOAT_EQ(controller.control.x, 0.f);
    EXPECT_FLOAT_EQ(controller.robot_command.motor_command.dq[12], 0.f);
    controller.control.SetKeyboard(Input::Keyboard::W);
    ASSERT_EQ(Step(1.305), return_type::OK);
    EXPECT_FLOAT_EQ(controller.robot_command.motor_command.kp[2], 25.f);
    EXPECT_FLOAT_EQ(controller.robot_command.motor_command.kd[12], .8f);
    ASSERT_EQ(controller.history_obs.size(), 708u);
    const auto first = controller.history_obs;
    const auto patch = controller.ForwardHistory(first);
    const auto grid = controller.lidar_elevation;
    controller.lidar_elevation.assign(4608, 0.f);
    EXPECT_NE(controller.ForwardHistory(first), patch);
    controller.lidar_elevation = grid;
    const auto previous_actions = controller.obs.actions;
    EXPECT_TRUE(std::all_of(first.begin() + 354, first.begin() + 649, [](float v) { return v == 0.f; }));
    states[54] = 0.4;
    ASSERT_EQ(Step(1.310), return_type::OK);
    EXPECT_TRUE(std::equal(first.begin(), first.begin() + 354, controller.history_obs.begin()));
    EXPECT_TRUE(std::equal(previous_actions.begin(), previous_actions.end(), controller.history_obs.end() - 16));
    ASSERT_EQ(Step(1.315), return_type::OK);
    EXPECT_FLOAT_EQ(controller.history_obs[649], 0.f);
    EXPECT_FLOAT_EQ(controller.history_obs[650], 0.f);
    EXPECT_EQ(controller.robot_command.motor_command.q, controller.output_dof_pos);
    ASSERT_EQ(Step(1.320), return_type::OK);
    EXPECT_TRUE(std::equal(first.begin(), first.begin() + 354, controller.history_obs.begin()));
    const auto fourth = controller.obs.actions;
    ASSERT_EQ(Step(1.325), return_type::OK);
    EXPECT_TRUE(std::equal(fourth.begin(), fourth.end(), controller.history_obs.begin() + 338));
    const auto progress = controller.stones_progress;
    controller.control.SetKeyboard(Input::Keyboard::Space);
    ASSERT_EQ(Step(1.33), return_type::OK);
    EXPECT_FLOAT_EQ(controller.stones_progress, progress);
    EXPECT_FLOAT_EQ(controller.robot_command.motor_command.dq[12], 0.f);
    controller.control.SetKeyboard(Input::Keyboard::Num9);
    ASSERT_EQ(Step(1.335), return_type::OK);
    ASSERT_EQ(controller.history_obs.size(), 354u);
    EXPECT_TRUE(std::equal(controller.history_obs.begin(), controller.history_obs.begin() + 59, controller.history_obs.end() - 59));
    EXPECT_EQ(controller.config_name, "bar");
    EXPECT_EQ(controller.obs.actions.size(), 16u);
}

TEST_F(DogW1ControllerTest, PublishesActorHistoryForStudent)
{
    using Array = std_msgs::msg::Float32MultiArray;
    auto listener = std::make_shared<rclcpp::Node>("test_student_history");
    std::vector<float> received;
    auto sub = listener->create_subscription<Array>("/dog_w1/policy_history", rclcpp::SensorDataQoS().keep_last(1),
        [&](Array::ConstSharedPtr msg) { received = msg->data; });
    ASSERT_EQ(Step(1.0), return_type::OK);
    controller.fsm.RequestStateChange("RLFSMStateRLLocomotion");
    ASSERT_EQ(Step(1.005), return_type::OK);
    for (int i = 1; i <= 100 && received.empty(); ++i)
    {
        ASSERT_EQ(Step(1.0 + 0.02 * i), return_type::OK);
        rclcpp::sleep_for(std::chrono::milliseconds(10));
        rclcpp::spin_some(listener);
    }
    ASSERT_EQ(received.size(), 354u);
    EXPECT_EQ(received, controller.history_obs);
}

TEST_F(DogW1ControllerTest, MatchesExportedHIMAndWheelActionContract)
{
    ASSERT_EQ(efforts.size(), 16u);
    ASSERT_EQ(Step(1.0), return_type::OK);
    controller.fsm.RequestStateChange("RLFSMStateRLLocomotion");
    ASSERT_EQ(Step(1.005), return_type::OK);
    ASSERT_TRUE(controller.rl_init_done);
    ASSERT_EQ(Step(1.020), return_type::OK);
    EXPECT_EQ(controller.history_obs.size(), 354u);
    EXPECT_EQ(controller.obs.actions.size(), 16u);
    EXPECT_NEAR(controller.gait_clock.Phase(), 0.0, 1e-6);
    // Wheel angles must never enter the position observation.
    for (size_t i = 12; i < 16; ++i) states[3*i] = 123.0;
    controller.control.x = 0.2f;
    ASSERT_EQ(Step(1.040), return_type::OK);
    EXPECT_NEAR(controller.gait_clock.Phase(), 0.04, 1e-6);
    const auto observation = controller.ComputeObservation();
    EXPECT_NEAR(observation[0], std::sin(2.0 * std::acos(-1.0) * 0.04), 1e-5);
    for (size_t i = 12; i < 16; ++i) EXPECT_FLOAT_EQ(observation[11+i], 0.0);
    std::vector<float> actions(16, 1.0f), position, velocity, torque;
    controller.ComputeOutput(actions, position, velocity, torque);
    // Per-joint signs encode the mirrored CAD joint axes and live in the yaml,
    // so compare against the configured scales instead of hard-coding them.
    const auto action_scale = controller.params.Get<std::vector<float>>("action_scale");
    const auto default_pos = controller.params.Get<std::vector<float>>("default_dof_pos");
    EXPECT_NEAR(position[0], action_scale[0] + default_pos[0], 1e-6);
    EXPECT_NEAR(position[1], action_scale[1] + default_pos[1], 1e-6);
    EXPECT_FLOAT_EQ(velocity[0], 0.0f);
    for (size_t i = 12; i < 16; ++i) {
        EXPECT_FLOAT_EQ(position[i], 0.0f);
        EXPECT_FLOAT_EQ(velocity[i], action_scale[i]);
    }
    controller.control.x = 0.0f;
    ASSERT_EQ(Step(1.060), return_type::OK);
    EXPECT_NEAR(controller.gait_clock.Phase(), 0.0, 1e-6);
    for (auto effort : efforts) EXPECT_TRUE(std::isfinite(effort));
}

TEST_F(DogW1ControllerTest, WheelPDUsesVelocityWithZeroPositionStiffness)
{
    ASSERT_EQ(Step(1.0), return_type::OK);
    for (size_t i = 12; i < 16; ++i) {
        controller.robot_command.motor_command.kp[i] = 0.0;
        controller.robot_command.motor_command.kd[i] = 0.8;
        controller.robot_command.motor_command.dq[i] = 5.0;
        states[3*i] = 100.0; // continuous wheel rotation does not create position torque
        states[3*i+1] = 2.0;
    }
    ASSERT_EQ(Step(1.001), return_type::OK);
    for (size_t i = 12; i < 16; ++i) EXPECT_NEAR(efforts[i], 2.4, 1e-5);
}

TEST(GaitClockTest, DogW1ResetsOnStopAndAcceptsPureYaw)
{
    GaitClock clock;
    ASSERT_TRUE(clock.ConfigureFromYaml(YAML::Load(
        "version: 1\nmode: command_reset\ncycle_time: 0.5\ntranslation_threshold: 0.05\nyaw_threshold: 0.05"), 0.02));
    clock.Update({0.0, 0.0, 0.2}, 0.02);
    EXPECT_NEAR(clock.Phase(), 0.04, 1e-6);
    clock.Update({0.02, 0.0, 0.0}, 0.02);
    EXPECT_FLOAT_EQ(clock.Phase(), 0.0);
    clock.Update({0.03, 0.04, 0.0}, 0.02);
    EXPECT_NEAR(clock.Phase(), 0.04, 1e-6);
}

#ifdef USE_TORCH
TEST(DogW1ModelTest, ExportIncludesEstimatorAndCorrectActorDimensions)
{
    auto module = torch::jit::load(std::string(POLICY_DIR) + "/dog_w1/robot_lab/policy.pt");
    const auto actor = module.attr("actor").toModule();
    const auto estimator = module.attr("estimator").toModule();
    EXPECT_EQ(actor.attr("0").toModule().attr("weight").toTensor().size(1), 78);
    EXPECT_EQ(actor.attr("6").toModule().attr("weight").toTensor().size(0), 16);
    EXPECT_EQ(estimator.attr("0").toModule().attr("weight").toTensor().size(1), 354);
    EXPECT_EQ(estimator.attr("4").toModule().attr("weight").toTensor().size(0), 19);
}
#endif

#include "dog_w1_hardware.hpp"
TEST(DogW1HardwareTest, MapsLegsAndWheelsInBothDirections)
{
    const std::vector<int64_t> mapping{1,0,3,2};
    EXPECT_NO_THROW(dog_w1_hardware::ValidateMapping(mapping));
    EXPECT_THROW(dog_w1_hardware::ValidateMapping({0,0,2,3}), std::runtime_error);
    std::array<LegState_t,4> hardware{};
    for (int leg=0;leg<4;++leg) {
        hardware[leg].wheel.omega=100+leg;
        for(int j=0;j<3;++j) hardware[leg].joint[j].rad=10*leg+j;
    }
    RobotState<float> state;
    state.motor_state.resize(16);
    dog_w1_hardware::Read(hardware,mapping,state);
    EXPECT_FLOAT_EQ(state.motor_state.q[0],10);
    EXPECT_FLOAT_EQ(state.motor_state.q[3],0);
    EXPECT_FLOAT_EQ(state.motor_state.q[6],30);
    EXPECT_FLOAT_EQ(state.motor_state.dq[12],101);
    EXPECT_FLOAT_EQ(state.motor_state.dq[15],102);
    RobotCommand<float> command;
    command.motor_command.resize(16);
    command.motor_command.q[0]=0.2;
    command.motor_command.kp[0]=25;
    command.motor_command.dq[12]=50;
    command.motor_command.dq[15]=-10;
    const auto target=dog_w1_hardware::Write(command,mapping,30);
    EXPECT_FLOAT_EQ(target[1].joint[0].rad,0.2);
    EXPECT_FLOAT_EQ(target[1].joint[0].kp,25);
    EXPECT_FLOAT_EQ(target[1].wheel.omega,30);
    EXPECT_FLOAT_EQ(target[2].wheel.omega,-10);
    command.motor_command.dq[12]=std::numeric_limits<float>::quiet_NaN();
    EXPECT_THROW(dog_w1_hardware::Write(command,mapping,30),std::runtime_error);
}

TEST_F(DogW1ControllerTest, ResidualFourInputsAndContactGate)
{
    // 不打开串口。给实机路径注入定位、四轮载荷、四通道图和静止姿态。
    auto node=controller.get_node();
    DogW1Stones stones;
    controller.residual_stones=true;
    stones.Subscribe(node,controller,false);
    controller.config_name="stones";
    controller.InitRL("dog_w1/stones_residual");
    controller.rl_init_done=true;
    controller.robot_state.motor_state.q=controller.params.Get<std::vector<float>>("default_dof_pos");
    controller.robot_state.imu.quaternion={1,0,0,0};
    auto qos=rclcpp::SensorDataQoS().keep_last(1);
    using Grid=sensor_msgs::msg::Image;
    using Loads=std_msgs::msg::Float32MultiArray;
    using Odom=nav_msgs::msg::Odometry;
    auto map=rclcpp::create_publisher<Grid>(*node,"/dog_w1/stones_elevation",qos);
    auto pose=rclcpp::create_publisher<Odom>(*node,"/dog_w1/stones_odom",qos);
    auto force=rclcpp::create_publisher<Loads>(*node,"/dog_w1/wheel_loads",qos);
    Grid g;
    g.header.frame_id="base_yaw_forward_left_up";
    g.height=96; g.width=64; g.step=1024; g.encoding="32FC4"; g.data.resize(96*1024);
    float pixel[]={-.246f,1.f,1.f,1.f};
    for (size_t k=0;k<g.data.size();k+=16) std::memcpy(g.data.data()+k,pixel,16);
    Loads f;
    f.data={42,42,42,42};
    Odom odom;
    odom.header.frame_id="stones_start";
    odom.pose.pose.position.x=.25;
    odom.pose.pose.position.z=.446;
    odom.pose.pose.orientation.w=1;
    stones.Read(controller,node->now());
    EXPECT_FALSE(controller.stones_ready);
    auto refresh=[&]() {
        g.header.stamp=odom.header.stamp=node->now();
        pose->publish(odom); map->publish(g); force->publish(f);
        rclcpp::sleep_for(std::chrono::milliseconds(3));
        rclcpp::spin_some(node->get_node_base_interface());
        stones.Read(controller,node->now());
    };
    for (int i=0;i<40 && !controller.stones_ready;i++) refresh();
    ASSERT_TRUE(controller.stones_ready);
    controller.control.x=.3;
    stones.Run(controller);
    ASSERT_EQ(controller.history_obs.size(),354u);
    ASSERT_EQ(controller.obs.actions.size(),16u);
    auto first=controller.history_obs;
    for (int i=0;i<3;++i) stones.Run(controller);
    EXPECT_EQ(controller.history_obs,first);
    for (int i=0;i<190;++i) stones.Run(controller);
    EXPECT_FLOAT_EQ(controller.stones_target[0],1.f);
    EXPECT_FLOAT_EQ(controller.stones_target[7],1.f);
    EXPECT_NEAR(controller.stones_target[4],.49f,1e-5);
    EXPECT_NEAR(controller.stones_progress,.44f,1e-4);
    for (auto w:controller.robot_command.motor_command.dq) EXPECT_LE(std::abs(w),12.f);
    controller.control.x=0;
    stones.Run(controller);
    for (auto w:controller.robot_command.motor_command.dq) EXPECT_EQ(w,0.f);
    f.data[0]=NAN;
    refresh();
    EXPECT_FALSE(controller.stones_ready);
    g.width=48;
    f.data[0]=42;
    refresh();
    EXPECT_FALSE(controller.stones_ready);
}
