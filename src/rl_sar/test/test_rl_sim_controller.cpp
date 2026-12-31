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

TEST_F(DogW1ControllerTest, PublishesActorHistory)
{
    using Array = std_msgs::msg::Float32MultiArray;
    auto listener = std::make_shared<rclcpp::Node>("test_policy_history");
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

TEST_F(DogW1ControllerTest, GapOdometryFrameAndPrediction)
{
    auto node=controller.get_node();
    DogW1Stones planner;
    planner.Subscribe(node,controller,false,true);
    controller.config_name="gap";
    controller.robot_state.motor_state.q=controller.params.Get<std::vector<float>>("default_dof_pos");
    controller.robot_state.imu.quaternion={1,0,0,0};
    using Odom=nav_msgs::msg::Odometry;
    auto pub=rclcpp::create_publisher<Odom>(*node,"/dog_w1/gap_odom",rclcpp::SensorDataQoS().keep_last(1));
    Odom odom;
    odom.header.frame_id="gap_start";
    odom.child_frame_id="base";
    odom.pose.pose.position.z=.606;
    odom.pose.pose.orientation.w=1.;
    odom.twist.twist.linear.x=.3;
    odom.twist.twist.angular.z=.5;
    auto stamp=node->now();
    odom.header.stamp=stamp;
    for (int i=0;i<40 && !controller.gap_ready;++i) {
        pub->publish(odom);
        rclcpp::sleep_for(std::chrono::milliseconds(2));
        rclcpp::spin_some(node->get_node_base_interface());
        planner.Read(controller,stamp+rclcpp::Duration::from_seconds(.01));
    }
    ASSERT_TRUE(controller.gap_ready);
    EXPECT_FALSE(controller.stones_ready);
    controller.fsm.RequestStateChange("RLFSMStateRLLocomotion");
    controller.StateController(&controller.robot_state,&controller.robot_command);
    ASSERT_TRUE(controller.rl_init_done);
    // 等待重新授权时保持上一策略腿姿，清除速度及前馈力矩。
    auto& cmd=controller.robot_command.motor_command;
    cmd.q[1]=-.63f;
    cmd.dq[12]=3.f;
    cmd.tau[1]=1.f;
    planner.Run(controller);
    EXPECT_FLOAT_EQ(cmd.q[1],-.63f);
    EXPECT_FLOAT_EQ(cmd.dq[12],0.f);
    EXPECT_FLOAT_EQ(cmd.tau[1],0.f);
    EXPECT_EQ(controller.episode_length_buf,0);
    controller.control.x=.3;
    planner.Run(controller);
    EXPECT_NEAR(controller.stones_map_pose[0],.003,1e-6);
    EXPECT_NEAR(controller.stones_map_pose[4],std::sin(.005),1e-6);
    planner.UpdatePose(controller,odom,.020);
    EXPECT_TRUE(controller.gap_ready);
    planner.UpdatePose(controller,odom,.020000001);
    EXPECT_FALSE(controller.gap_ready);
    planner.Read(controller,stamp+rclcpp::Duration::from_seconds(.021));
    EXPECT_FALSE(controller.gap_ready);
    odom.header.frame_id="stones_start";
    odom.header.stamp=node->now();
    pub->publish(odom);
    rclcpp::sleep_for(std::chrono::milliseconds(3));
    rclcpp::spin_some(node->get_node_base_interface());
    planner.Read(controller,node->now());
    EXPECT_FALSE(controller.gap_ready);
    EXPECT_FALSE(controller.stones_ready);
}

TEST_F(DogW1ControllerTest, ResidualMapPoseAndMileageGate)
{
    // 不打开串口。给实机路径注入定位和静止姿态，不需要外部轮载或高程图。
    auto node=controller.get_node();
    DogW1Stones stones;
    stones.Subscribe(node,controller,false);
    controller.config_name="stones";
    controller.robot_state.motor_state.q=controller.params.Get<std::vector<float>>("default_dof_pos");
    controller.robot_state.imu.quaternion={1,0,0,0};
    auto qos=rclcpp::SensorDataQoS().keep_last(1);
    using Odom=nav_msgs::msg::Odometry;
    auto pose=rclcpp::create_publisher<Odom>(*node,"/dog_w1/stones_odom",qos);
    Odom odom;
    odom.child_frame_id="base";
    odom.header.frame_id="stones_start";
    odom.pose.pose.position.x=.05;
    odom.pose.pose.position.z=.446;
    odom.pose.pose.orientation.w=1;
    stones.Read(controller,node->now());
    EXPECT_FALSE(controller.stones_ready);
    auto refresh=[&]() {
        odom.header.stamp=node->now();
        pose->publish(odom);
        rclcpp::sleep_for(std::chrono::milliseconds(3));
        rclcpp::spin_some(node->get_node_base_interface());
        stones.Read(controller,node->now());
    };
    for (int i=0;i<40 && !controller.stones_ready;i++) refresh();
    ASSERT_TRUE(controller.stones_ready);
    controller.fsm.RequestStateChange("RLFSMStateRLLocomotion");
    controller.StateController(&controller.robot_state,&controller.robot_command);
    ASSERT_TRUE(controller.rl_init_done);
    controller.control.x=.3;
    stones.Run(controller);
    ASSERT_EQ(controller.history_obs.size(),354u);
    ASSERT_EQ(controller.obs.actions.size(),16u);
    ASSERT_EQ(controller.stones_map_pose.size(),5u);
    EXPECT_FLOAT_EQ(controller.stones_map_pose[0],.25f);
    EXPECT_FLOAT_EQ(controller.stones_map_pose[1],0.f);
    EXPECT_FLOAT_EQ(controller.stones_map_pose[2],.446f);
    EXPECT_FLOAT_EQ(controller.stones_map_pose[3],1.f);
    EXPECT_FLOAT_EQ(controller.stones_map_pose[4],0.f);
    EXPECT_FLOAT_EQ(controller.stones_target[7],0.f);
    auto first=controller.history_obs;
    for (int i=0;i<3;++i) stones.Run(controller);
    EXPECT_EQ(controller.history_obs,first);
    for (int i=0;i<190;++i) stones.Run(controller);
    EXPECT_FLOAT_EQ(controller.stones_target[0],1.f);
    EXPECT_FLOAT_EQ(controller.stones_target[7],1.f);
    EXPECT_NEAR(controller.stones_target[4],.49f,1e-5);
    EXPECT_NEAR(controller.stones_target[5],.20f,1e-5);
    EXPECT_NEAR(controller.stones_target[6],-.246f,1e-6);
    EXPECT_NEAR(controller.stones_progress,.20+(193*.005-.22)*.22,1e-3);
    for (auto w:controller.robot_command.motor_command.dq) EXPECT_LE(std::abs(w),12.f);
    for (int i=0;i<354;i+=59) {
        EXPECT_FLOAT_EQ(controller.history_obs[i],0.f);
        EXPECT_FLOAT_EQ(controller.history_obs[i+1],1.f);
        EXPECT_FLOAT_EQ(controller.history_obs[i+8],.22f);
    }
    odom.pose.pose.position.y=.02;
    odom.pose.pose.orientation.w=std::cos(.05);
    odom.pose.pose.orientation.z=std::sin(.05);
    refresh();
    ASSERT_TRUE(controller.stones_ready);
    for (int i=0;i<4;++i) stones.Run(controller);
    EXPECT_FLOAT_EQ(controller.stones_map_pose[1],.02f);
    EXPECT_NEAR(controller.stones_map_pose[3],std::cos(.1),1e-6);
    EXPECT_NEAR(controller.stones_map_pose[4],std::sin(.1),1e-6);
    EXPECT_NEAR(controller.stones_target[4],.49*std::cos(.1)+.18*std::sin(.1),1e-6);
    EXPECT_NEAR(controller.stones_target[5],.18*std::cos(.1)-.49*std::sin(.1),1e-6);
    EXPECT_NEAR(controller.stones_target[6],-.246,1e-6);
    controller.control.x=0;
    stones.Run(controller);
    for (auto w:controller.robot_command.motor_command.dq) EXPECT_EQ(w,0.f);
    odom.header.frame_id="odom";
    refresh();
    EXPECT_FALSE(controller.stones_ready);
    odom.header.frame_id="stones_start";
    odom.pose.pose.position.x=NAN;
    refresh();
    EXPECT_FALSE(controller.stones_ready);
    odom.pose.pose.position.x=.05;
    refresh();
    ASSERT_TRUE(controller.stones_ready);
    controller.control.x=.3;
    stones.Run(controller);
    auto& dq=controller.robot_command.motor_command.dq;
    ASSERT_TRUE(std::any_of(dq.begin()+12,dq.end(),[](float v){return std::abs(v)>.01f;}));
    // 固定机身里程到落地后等待 12 个 50 Hz 帧才换步，不读取接触力。
    bool advanced=false;
    for (int i=0;i<400 && !advanced;++i) {
        stones.Run(controller);
        advanced=std::all_of(controller.stones_target.begin(),controller.stones_target.end(),
                             [](float v){return v==0.f;});
    }
    EXPECT_TRUE(advanced);
    stones.Read(controller,node->now()+rclcpp::Duration::from_seconds(.11));
    EXPECT_FALSE(controller.stones_ready);
    controller.StateController(&controller.robot_state,&controller.robot_command);
    EXPECT_FALSE(controller.rl_init_done);
    for (auto w:dq) EXPECT_EQ(w,0.f);
    controller.StateController(&controller.robot_state,&controller.robot_command);
    EXPECT_EQ(controller.fsm.current_state_->GetStateName(),"RLFSMStateGetUp");
}
