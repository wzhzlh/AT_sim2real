#include "inference_runtime.hpp"
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp/rclcpp.hpp>
#include "dog_w1_elevation.hpp"
#include <std_msgs/msg/float32_multi_array.hpp>
#include <algorithm>
#include <filesystem>
#include <yaml-cpp/yaml.h>
#include <chrono>
#include <cmath>
#include <cstring>

int main(int argc, char **argv)
{
    using Array = std_msgs::msg::Float32MultiArray;
    constexpr size_t nx = 48, ny = 48, cells = nx * ny;
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("dog_w1_student");
#ifdef STUDENT_USE_PT
    const std::string file = "policy.pt";
#else
    const std::string file = "policy.onnx";
#endif
    const auto path = node->declare_parameter<std::string>(
        "model_path", ament_index_cpp::get_package_share_directory("rl_sar") + "/policy/dog_w1/stones/" + file);
    const double timeout = node->declare_parameter("grid_timeout_s", 0.30);
    if (!std::isfinite(timeout) || timeout <= 0)
    {
        RCLCPP_ERROR(node->get_logger(), "grid_timeout_s 必须为正数");
        return 1;
    }
    const std::vector<std::vector<int64_t>> shapes{{1, 708}, {1, 2, nx, ny}};
    std::vector<std::vector<float>> inputs{std::vector<float>(708), std::vector<float>(2 * cells)};
    auto model = InferenceRuntime::ModelFactory::load_model(path);
    auto valid_actions = [](const std::vector<float>& values) {
        return values.size() == 16 && std::all_of(values.begin(), values.end(),
            [](float value) { return std::isfinite(value); });
    };
    if (!model)
    {
        RCLCPP_ERROR(node->get_logger(), "双输入模型预检失败 %s", path.c_str());
        return 1;
    }

    // 两代网络的输入输出形状相同，必须依据模型元数据区分动作语义。
    const auto folder = std::filesystem::path(path).parent_path();
    auto metadata = folder / "metadata.yaml";
    if (!std::filesystem::exists(metadata))
        metadata = folder / "policy_metadata.json";
    bool direct;
    std::string layout;
    try
    {
        const auto config = YAML::LoadFile(metadata.string());
        const auto grid = config["grid"];
        if (grid["frame"].as<std::string>() != "mid360_yaw" ||
            grid["local_shape_xy"].as<std::vector<int>>() != std::vector<int>{48, 48})
            throw std::runtime_error("需要倒装 MID-360 的 48×48 学生模型和配套元数据");
        if (!valid_actions(model->forward(inputs, shapes)))
            throw std::runtime_error("双输入模型预检失败");
        layout = config["proprio_layout"].as<std::string>("");
        if (layout != "stones_unified_v1" || config["history_dim"].as<int>() != 708)
            throw std::runtime_error("需要 708 维双历史学生");
        direct = !config["requires_stones_controller"].as<bool>();
        if (direct && config["action_mode"].as<std::string>() != "direct_joint_targets_normalized")
            throw std::runtime_error("未知的直接动作格式");
    }
    catch (const std::exception& error)
    {
        RCLCPP_ERROR(node->get_logger(), "Student 加载失败 %s", error.what());
        return 1;
    }
    const char* topic = direct ? "/dog_w1/student_joint_actions" : "/dog_w1/student_actions";
    auto actions = node->create_publisher<Array>(topic, 1);
    const auto qos = rclcpp::SensorDataQoS().keep_last(1);
    DogW1Elevation elevation;
    elevation.Subscribe(node, timeout);
    auto history_sub = node->create_subscription<Array>("/dog_w1/policy_history", qos,
        [&](Array::ConstSharedPtr history) {
            const std::string label = history->layout.dim.empty() ? "" : history->layout.dim.front().label;
            if (label != layout) return;
            if (!elevation.Read(node->now(), inputs[1]))
            {
                RCLCPP_WARN_THROTTLE(node->get_logger(), *node->get_clock(), 2000,
                    "等待有效雷达栅格，暂停发布 Student 动作");
                return;
            }
            if (history->data.size() != 708 || history->layout.data_offset != 0 ||
                !std::all_of(history->data.begin(), history->data.end(), [](float v) { return std::isfinite(v); }))
                return;
            inputs[0] = history->data;
            Array output;
            output.data = model->forward(inputs, shapes);
            if (valid_actions(output.data))
                actions->publish(output);
            else
                RCLCPP_ERROR_THROTTLE(node->get_logger(), *node->get_clock(), 2000, "Student 输出异常");
        });
    RCLCPP_INFO(node->get_logger(), "Student %s 输出到 %s", path.c_str(), topic);
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
