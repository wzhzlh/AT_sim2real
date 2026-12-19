#include <algorithm>
#include <cmath>
#include <cstring>
#include <random>
#include <pluginlib/class_list_macros.hpp>
#include <robot_msgs/msg/stones_elevation.hpp>
#include <sensor_msgs/msg/image.hpp>
#include "mujoco_ros2_control_plugins/mujoco_ros2_control_plugins_base.hpp"

namespace mujoco_ros2_control_plugins
{
class DogElevation : public MuJoCoROS2ControlPluginBase, public SceneOverlaySource
{
  static constexpr int rays = 20000, side = 48, cells = side * side;
  static constexpr int local_nx = 96, local_ny = 64, local_cells = local_nx * local_ny;
  struct Cell
  {
    double stamp = -5;
    double height = 0;
    int x = 0, y = 0;
  };
  Cell grid_[256 * 256];
  mjtNum directions_[3 * rays], distances_[rays];
  int ids_[rays], lidar_ = -1;
  double scan_ = -1, publish_ = -1;
  std::vector<mjvGeom> markers_;
  std::mt19937 random_{42};
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr publisher_;
  rclcpp::Publisher<robot_msgs::msg::StonesElevation>::SharedPtr local_publisher_;

public:
  bool init(rclcpp::Node::SharedPtr node, const mjModel* model, mjData*) override
  {
    const std::string param = "mujoco_plugins.elevation.visualize";
    if (!node->has_parameter(param)) node->declare_parameter(param, false);
    if (node->get_parameter(param).as_bool())
    {
      overlay = std::make_shared<SceneOverlay>();
      overlay->geoms.reserve(local_cells);
      markers_.reserve(local_cells);
    }
    lidar_ = mj_name2id(model, mjOBJ_SITE, "mid360");
    publisher_ = node->create_publisher<sensor_msgs::msg::Image>(
        "/dog_w1/lidar_elevation", rclcpp::SensorDataQoS().keep_last(1));
    local_publisher_ = node->create_publisher<robot_msgs::msg::StonesElevation>(
        "/dog_w1/stones_elevation", rclcpp::SensorDataQoS().keep_last(1));
    return lidar_ >= 0;
  }

  void on_reset(mjData*) override
  {
    std::fill_n(grid_, 256 * 256, Cell{});
    scan_ = publish_ = -1;
    if (overlay)
    {
      std::lock_guard<std::mutex> lock(overlay->mutex);
      overlay->geoms.clear();
    }
  }

  void update_read(const mjModel* model, mjData* data) override
  {
    const double now = data->time;
    if (now < publish_) on_reset(data);
    if (now - publish_ < 0.02 - 1e-9) return;
    publish_ = now;
    // read 快照只有 qpos 等状态，先更新机身与场景几何的世界位姿。
    mj_fwdPosition(model, data);
    const auto* pos = data->site_xpos + 3 * lidar_;
    const auto* rot = data->site_xmat + 9 * lidar_;
    // 与 stones_lidar.py 一致，在世界坐标系缓存每次扫描的最高回波。
    if (now - scan_ >= 0.1 - 1e-9)
    {
      scan_ = now;
      std::uniform_real_distribution<double> uniform;
      std::normal_distribution<double> noise;
      for (int i = 0; i < rays; ++i)
      {
        const double az = (360 * uniform(random_) + 0.15 * noise(random_)) * mjPI / 180;
        const double el = (59 * uniform(random_) - 7 + 0.15 * noise(random_)) * mjPI / 180;
        // site 的旋转矩阵已包含倒装外参。
        const mjtNum ray[] = {cos(el) * cos(az), cos(el) * sin(az), sin(el)};
        mju_mulMatVec3(directions_ + 3 * i, rot, ray);
      }
      // dog_w1 的机身和四肢使用组 1，射线仅检测场景。
      const mjtByte groups[] = {1, 0, 1, 1, 1, 1};
      mj_multiRay(model, data, pos, directions_, groups, 1, -1, ids_, distances_, nullptr, rays, 5);
      for (int i = 0; i < rays; ++i)
      {
        if (distances_[i] < 0.1 || distances_[i] > 5) continue;
        const double d = distances_[i] + 0.03 * noise(random_);
        const auto* ray = directions_ + 3 * i;
        const int x = static_cast<int>(floor((pos[0] + d * ray[0]) / 0.05));
        const int y = static_cast<int>(floor((pos[1] + d * ray[1]) / 0.05));
        auto& cell = grid_[(x & 255) * 256 + (y & 255)];
        const double z = pos[2] + d * ray[2];
        if (cell.stamp != now || z > cell.height) cell = {now, z, x, y};
      }
    }

    sensor_msgs::msg::Image msg;
    msg.header.stamp = rclcpp::Time(static_cast<int64_t>(std::llround(now * 1e9)));
    msg.header.frame_id = "mid360_yaw";
    msg.height = side;
    msg.width = side;
    msg.encoding = "32FC2";
    msg.step = side * 2 * sizeof(float);
    msg.data.resize(msg.height * msg.step);
    const double lidar_yaw = atan2(rot[3], rot[0]);
    const double lc = cos(lidar_yaw), ls = sin(lidar_yaw);
    for (int i = 0; i < cells; ++i)
    {
      // 栅格行向前、列向右，格心关于雷达原点对称。
      const double dx = -1.175 + 0.05 * (i / side), dy = -1.175 + 0.05 * (i % side);
      const double wx = pos[0] + lc * dx + ls * dy, wy = pos[1] + ls * dx - lc * dy;
      const int x = static_cast<int>(floor(wx / 0.05));
      const int y = static_cast<int>(floor(wy / 0.05));
      const auto& cell = grid_[(x & 255) * 256 + (y & 255)];
      if (cell.x != x || cell.y != y || now - cell.stamp >= 4) continue;
      const float pair[] = {static_cast<float>(cell.height - pos[2]), 1.f};
      std::memcpy(msg.data.data() + i * sizeof(pair), pair, sizeof(pair));
    }

    // 与策略输入一致：base_yaw_forward_left_up 系 96×64 局部高程图，实机由外部建图端发布同一消息。
    const auto* base = data->xmat + 9 * model->jnt_bodyid[0];
    const double base_yaw = atan2(base[3], base[0]);
    const double bc = cos(base_yaw), bs = sin(base_yaw);
    const double bx = data->qpos[0], by = data->qpos[1], bz = data->qpos[2];
    const double ox = pos[0] - bx, oy = pos[1] - by, oz = pos[2] - bz;
    robot_msgs::msg::StonesElevation local;
    local.header = msg.header;
    local.header.frame_id = "base_yaw_forward_left_up";
    local.height = local_nx;
    local.width = local_ny;
    local.resolution = 0.025f;
    local.height_from_base.assign(local_cells, 0.f);
    local.valid.assign(local_cells, 0.f);
    local.confidence.assign(local_cells, 0.f);
    local.edge_score.assign(local_cells, 0.f);
    int sum[local_nx + 1][local_ny + 1]{};
    for (int i = 0; i < local_nx; ++i)
    {
      for (int j = 0; j < local_ny; ++j)
      {
        const double x = (i + 0.5) * 0.025 - 0.8, y = (j + 0.5) * 0.025 - 0.8;
        const double dx = bc * x - bs * y - ox, dy = bs * x + bc * y - oy;
        const int a = static_cast<int>(std::lround((lc * dx + ls * dy + 1.175) / 0.05));
        const int bcol = static_cast<int>(std::lround((ls * dx - lc * dy + 1.175) / 0.05));
        float pair[2]{};
        bool valid = false;
        if (a >= 0 && a < side && bcol >= 0 && bcol < side)
        {
          std::memcpy(pair, msg.data.data() + (a * side + bcol) * sizeof(pair), sizeof(pair));
          valid = pair[1] > 0.5f;
        }
        const int idx = i * local_ny + j;
        local.height_from_base[idx] = valid ? static_cast<float>(pair[0] + oz) : 0.f;
        local.valid[idx] = valid ? 1.f : 0.f;
        local.confidence[idx] = valid ? 1.f / 3.f : 0.f;
        sum[i + 1][j + 1] = sum[i][j + 1] + sum[i + 1][j] - sum[i][j] + (valid && local.height_from_base[idx] + bz > 0.165);
      }
    }
    for (int i = 0; i < local_nx; ++i)
    {
      for (int j = 0; j < local_ny; ++j)
      {
        int score = 0;
        for (int k : {1, 2, 3})
        {
          const int a = std::max(i - k, 0), b1 = std::min(i + k + 1, local_nx);
          const int c = std::max(j - k, 0), e = std::min(j + k + 1, local_ny);
          const int n = sum[b1][e] - sum[a][e] - sum[b1][c] + sum[a][c];
          score += (n >= 0.88 * (2 * k + 1) * (2 * k + 1)) - (n == 0);
        }
        local.edge_score[i * local_ny + j] = static_cast<float>(score) / 3.f;
      }
    }

    markers_.clear();
    if (overlay)
    {
      // 与策略输入一致：base_yaw_forward_left_up 基座系 96×64 局部图，颜色按相对机身高度。
      const mjtNum mat[] = {bc, -bs, 0, bs, bc, 0, 0, 0, 1};
      for (int i = 0; i < local_nx; ++i)
      {
        for (int j = 0; j < local_ny; ++j)
        {
          const int idx = i * local_ny + j;
          if (!local.valid[idx]) continue;
          const double x = (i + 0.5) * 0.025 - 0.8, y = (j + 0.5) * 0.025 - 0.8;
          const mjtNum center[] = {bx + bc * x - bs * y, by + bs * x + bc * y, bz + local.height_from_base[idx] + 0.012};
          const mjtNum size[] = {0.011, 0.011, 0.002};
          const float t = std::clamp((local.height_from_base[idx] + 0.65f) / 0.5f, 0.f, 1.f);
          const float rgba[] = {t, 0.4f + 0.6f * (1.f - std::abs(2*t - 1)), 1.f - t, 0.8f};
          auto& geom = markers_.emplace_back();
          mjv_initGeom(&geom, mjGEOM_BOX, size, center, mat, rgba);
          geom.category = mjCAT_DECOR;
        }
      }
      std::lock_guard<std::mutex> lock(overlay->mutex);
      markers_.swap(overlay->geoms);
    }
    publisher_->publish(msg);
    local_publisher_->publish(local);
  }

  void cleanup() override { publisher_.reset(); local_publisher_.reset(); }
};
}
PLUGINLIB_EXPORT_CLASS(mujoco_ros2_control_plugins::DogElevation,
                       mujoco_ros2_control_plugins::MuJoCoROS2ControlPluginBase)
