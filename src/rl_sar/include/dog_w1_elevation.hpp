#pragma once
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <cmath>
#include <cstring>
#include <mutex>

// 实机、仿真和旁路推理共用同一套栅格解码与时效检查。
class DogW1Elevation
{
    using Image = sensor_msgs::msg::Image;
    using Clock = std::chrono::steady_clock;
    static constexpr size_t nx = 48, ny = 48, cells = nx * ny;
    std::mutex mutex;
    rclcpp::Time last_stamp{0, 0, RCL_ROS_TIME};
    Clock::time_point received;
    std::vector<float> values = std::vector<float>(2 * cells);
    bool ready = false;
    double timeout = 0.30;
    rclcpp::Subscription<Image>::SharedPtr subscription;

public:
    template<class Node>
    void Subscribe(const std::shared_ptr<Node>& node, double timeout_s = 0.30)
    {
        timeout = timeout_s;
        subscription = node->template create_subscription<Image>(
            "/dog_w1/lidar_elevation", rclcpp::SensorDataQoS().keep_last(1),
            [this, clock = node->get_clock(), logger = node->get_logger()](Image::ConstSharedPtr image) {
            std::lock_guard<std::mutex> lock(mutex);
            ready = false;
            if (image->encoding != "32FC2" || image->is_bigendian != 0 ||
                image->header.frame_id != "mid360_yaw" || image->height != nx ||
                image->width != ny || image->step < ny * 8 ||
                image->data.size() != nx * image->step || image->header.stamp.sec < 0 ||
                image->header.stamp.nanosec >= 1000000000u)
            {
                RCLCPP_WARN_THROTTLE(logger, *clock, 2000,
                    "栅格格式错误，期望 mid360_yaw 48行48列 小端 32FC2");
                return;
            }
            const rclcpp::Time stamp(image->header.stamp);
            const auto now = clock->now();
            const double age = (now - stamp).seconds();
            if (!stamp.nanoseconds() || age < -0.05 || age > timeout ||
                (stamp < last_stamp && (last_stamp - now).seconds() <= 0.05))
                return;

            // ROS 图像逐格交错，网络按通道连续存储。行对应 x，列对应 y。
            for (size_t x = 0; x < nx; ++x)
            {
                for (size_t y = 0; y < ny; ++y)
                {
                    float pair[2];
                    std::memcpy(pair, image->data.data() + x * image->step + y * sizeof(pair), sizeof(pair));
                    if ((pair[1] != 0 && pair[1] != 1) || (pair[1] == 1 && !std::isfinite(pair[0])))
                        return;
                    const size_t i = x * ny + y;
                    values[i] = pair[1] ? pair[0] : 0;
                    values[cells + i] = pair[1];
                }
            }
            last_stamp = stamp;
            received = Clock::now();
            ready = true;
        });
    }

    bool Read(const rclcpp::Time& now, std::vector<float>& output)
    {
        std::lock_guard<std::mutex> lock(mutex);
        const double age = (now - last_stamp).seconds();
        if (!ready || age < -0.05 || age > timeout ||
            std::chrono::duration<double>(Clock::now() - received).count() > timeout)
        {
            ready = false;
            output.clear();
            return false;
        }
        output = values;
        return true;
    }
};
