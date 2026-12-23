#include "dog_w1_stones.hpp"
#include <Eigen/Dense>
#include <filesystem>

namespace
{
using V = Eigen::Vector3d;
using M = Eigen::Matrix3d;
using Four = Eigen::Vector4d;
constexpr double speed = .26, dt = .005, radius = .0765;
// 训练工作区 stones_residual.py 当前标定值。
constexpr double lateral_shift = .065, exit_shift = .032, contact_d = 20., support_share = .85;
constexpr double side[] = {1,-1,1,-1};
// 与 Isaac Lab StonesPlanner.knots 一致。列为起摆、落地里程和轮心起止横坐标。
struct Knot { double begin, end, from, to; };
constexpr Knot knots[4][4] = {
    {{.32,.44,.575,.74},{.80,.93,.878,1.34},{1.40,1.53,1.478,1.94},{2.,2.13,2.078,2.54}},
    {{.46,.60,.575,1.04},{1.10,1.23,1.178,1.64},{1.70,1.83,1.778,2.24},{2.30,2.43,2.378,2.64}},
    {{.62,.75,.54,.722},{1.25,1.38,.87,1.322},{1.85,1.98,1.47,1.922},{2.45,2.58,2.07,2.54}},
    {{.95,1.08,.55,1.022},{1.55,1.68,1.17,1.622},{2.15,2.28,1.77,2.222},{2.71,2.84,2.37,2.62}}
};
constexpr int order[] = {0,4,8,1,12,5,9,2,13,6,10,3,14,7,11,15};

double braking(double travel)
{
    double b = std::clamp(travel - 2.87, 0., .36);
    return std::clamp(travel, 0., 3.23) - b*b/.72;
}

double path(int leg, double x, double& lift)
{
    double t = 0., a = leg < 2 ? .257 : -.257;
    lift = 0.;
    for (const auto& k : knots[leg]) {
        if (x < k.begin) {
            double u = (x-t)/(k.begin-t);
            return a + (k.from-a)*u - (leg >= 2 && t > 0. ? .14*u*(1-u) : 0.);
        }
        if (x <= k.end) {
            double u = (x-k.begin)/(k.end-k.begin);
            lift = 16*u*u*(1-u)*(1-u);
            return k.from + (k.to-k.from)*u*u*(3-2*u);
        }
        t = k.end;
        a = k.to;
    }
    constexpr double curve[] = {.40,.20,.22,0.};
    double u = (x-t)/(3.05-t);
    return a + ((leg < 2 ? 3.26 : 2.79)-a)*u - curve[leg]*u*(1-u);
}
}

void DogW1Stones::Init(RL& rl)
{
    const auto root = std::filesystem::path(POLICY_DIR);
    auto meta = YAML::LoadFile((root/"dog_w1/stones/policy_metadata.json").string());
    const auto scan = meta["terrain_scan"];
    if (meta["history_order"].as<std::string>() != "oldest_to_latest" ||
        meta["num_actor_obs"].as<int>() != 354 || meta["num_actions"].as<int>() != 16 ||
        scan["full_elevation_shape"].as<std::vector<int>>() != std::vector<int>{86,24} ||
        scan["stone_centers_shape"].as<std::vector<int>>() != std::vector<int>{6,3} ||
        scan["embedded_constants"].as<std::vector<std::string>>() !=
            std::vector<std::string>{"full_elevation","stone_centers"} ||
        scan["exported_inputs"].as<std::vector<std::string>>() !=
            std::vector<std::string>{"obs_history","map_pose","single_target"} ||
        meta["elevation_contract"]["map_pose"].as<std::vector<std::string>>() !=
            std::vector<std::string>{"base_x_m","base_y_m","base_z_m","cos_yaw","sin_yaw"})
        throw std::runtime_error("stones 导出接口不匹配");
    rl.stones_map_pose.assign(5, 0.f);
    rl.stones_target.assign(8, 0.f);
    char error[1024]{};
    auto file = root.parent_path()/"src/rl_sar_zoo/dog_w1_description/mjcf/scene_stones.xml";
    model_.reset(mj_loadXML(file.c_str(), nullptr, error, sizeof(error)));
    if (!model_ || model_->nv != 22 || model_->nq != 23)
        throw std::runtime_error(std::string("dog_w1 动力学模型加载失败 ") + error);
    data_.reset(mj_makeData(model_.get()));
    auto names = rl.params.Get<std::vector<std::string>>("joint_names");
    for (int j=0; j<16; ++j) {
        joints_[j] = mj_name2id(model_.get(), mjOBJ_JOINT, names.at(j).c_str());
        if (joints_[j] <= 0) throw std::runtime_error("关节缺失 " + names[j]);
    }
    for (int i=0; i<4; ++i) feet_[i] = model_->jnt_bodyid[joints_[12+(i^1)]];
}

// 定位使用起台坐标系。控制器只用关节和机身状态重建轮心、雅可比与重力补偿，不读取接触力。
void DogW1Stones::Read(RL& rl, const rclcpp::Time& now)
{
    rl.stones_ready = false;
    const auto clock = Clock::now();
    Odom::ConstSharedPtr odom;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!odom_ || clock-pose_received_ > std::chrono::milliseconds(100)) return;
        odom = odom_;
    }
    const auto age = (now-rclcpp::Time(odom->header.stamp)).seconds();
    if (age < -.02 || age > .1 || odom->header.frame_id != (sim_ ? "odom" : "stones_start")) return;
    const auto& pos = odom->pose.pose.position;
    const auto& q = odom->pose.pose.orientation;
    const auto& vel = odom->twist.twist.linear;
    Eigen::Quaterniond rot(q.w,q.x,q.y,q.z);
    if (!(std::abs(rot.norm()-1.) < .05)) return;
    rot.normalize();
    V base(pos.x-(sim_ ? 2.98 : 0.), pos.y-(sim_ ? 1.9 : 0.), pos.z);
    V velocity(vel.x,vel.y,vel.z);
    if (!sim_) velocity = rot * velocity;
    if (!base.allFinite() || !velocity.allFinite() || std::abs(base.y())>.25 || base.z()<.28 || base.z()>.75) return;
    const bool running = rl.rl_init_done && rl.config_name=="stones" && rl.episode_length_buf>0;
    if (!running && (base.x()<-.08 || base.x()>.31 || std::abs(base.y())>.09 ||
                     std::abs((rot*V::UnitX()).y())>.18 || (rot*V::UnitX()).x()<.9)) return;
    auto* m = model_.get();
    auto* d = data_.get();
    Eigen::Map<V>(d->qpos) = base+V(2.98,1.9,0.);
    d->qpos[3]=rot.w(); d->qpos[4]=rot.x(); d->qpos[5]=rot.y(); d->qpos[6]=rot.z();
    Eigen::Map<V>(d->qvel) = velocity;
    for (int i=0; i<3; ++i) d->qvel[3+i] = rl.robot_state.imu.gyroscope[i];
    const auto& motor = rl.robot_state.motor_state;
    for (int i=0; i<16; ++i) {
        int j = joints_[i];
        d->qpos[m->jnt_qposadr[j]] = motor.q[i];
        d->qvel[m->jnt_dofadr[j]] = motor.dq[i];
    }
    mj_forward(m,d);
    rl.stones_ready = true;
}

void DogW1Stones::Run(RL& rl)
{
    auto& out = rl.robot_command.motor_command;
    const auto& state = rl.robot_state;
    auto* m = model_.get();
    auto* d = data_.get();
    V base=Eigen::Map<V>(d->qpos)-V(2.98,1.9,0.);
    M rotation=Eigen::Quaterniond(d->qpos[3],d->qpos[4],d->qpos[5],d->qpos[6]).toRotationMatrix();
    double yaw=std::atan2(rotation(1,0),rotation(0,0));
    V gravity=-rotation.row(2).transpose();
    if (!rl.episode_length_buf) {
        step_=settled_=stalled_=0;
        active_=parked_=false;
        travel_=-.22*speed;
        rl.history_obs.clear();
        rl.obs.actions.assign(16,0.f);
        rl.stones_target.assign(8,0.f);
        scale_=rl.params.Get<std::vector<float>>("action_scale");
        kp_=rl.params.Get<std::vector<float>>("rl_kp");
        kd_=rl.params.Get<std::vector<float>>("rl_kd");
        std::copy_n(state.motor_state.q.begin(),12,hold_.begin());
    }
    // 只接受直行授权，零速和异常输入均不得推进里程或沿用轮速指令。
    if (!rl.stones_ready || !(rl.control.x>.05 && std::abs(rl.control.y)<.1 && std::abs(rl.control.yaw)<.1) ||
        parked_ || stalled_>800) {
        if (!rl.episode_length_buf) {
            out.q=rl.params.Get<std::vector<float>>("default_dof_pos");
            out.kp=rl.params.Get<std::vector<float>>("fixed_kp");
            out.kd=rl.params.Get<std::vector<float>>("fixed_kd");
        }
        std::fill(out.dq.begin(),out.dq.end(),0.f);
        std::fill(out.tau.begin(),out.tau.end(),0.f);
        return;
    }

    V feet[4], rel[4];
    for (int i=0; i<4; ++i) {
        feet[i]=Eigen::Map<V>(d->xpos+3*feet_[i])-V(2.98,1.9,0.);
        rel[i]=feet[i]-base;
    }
    // 50 Hz 维护单步指令和本体历史。步序只按参考里程与固定 12 帧等待推进。
    bool infer=(rl.episode_length_buf++ % 4 == 0);
    if (infer) {
        // 起台中心为水平原点，z 从地面量起。定位与落点共用同一帧机身姿态。
        rl.stones_map_pose={float(base.x()),float(base.y()),float(base.z()),float(cos(yaw)),float(sin(yaw))};
        auto& target=rl.stones_target;
        std::fill(target.begin(),target.end(),0.f);
        if (active_ && step_<16) {
            const auto& k=knots[order[step_]/4][order[step_]%4];
            if (travel_>=k.end-.001) {
                if (++settled_>=12) {
                    ++step_;
                    active_=false;
                    settled_=0;
                }
            } else settled_=0;
        } else settled_=0;
        if (!active_ && step_<16) {
            const auto& k=knots[order[step_]/4][order[step_]%4];
            if (base.x()>=k.begin-.14) active_=true;
        }
        if (active_ && step_<16) {
            int leg=order[step_]/4, n=order[step_]%4;
            const auto& k=knots[leg][n];
            double dx=k.to-base.x(), dy=side[leg]*.20-base.y();
            target[leg]=target[7]=1.f;
            target[4]=cos(yaw)*dx+sin(yaw)*dy;
            target[5]=cos(yaw)*dy-sin(yaw)*dx;
            target[6]=.20-base.z();
        }
        double vx=base.x()>2.95 ? 0. : speed;
        if (step_>=15) {
            vx=std::min(vx,std::max((2.95-base.x())*.9,.08));
            if (step_>=16 && base.x()>=2.8) vx=0.;
        }
        rl.obs.commands={float(vx),0.f,0.f};
        rl.obs.ang_vel=state.imu.gyroscope;
        rl.obs.base_quat=state.imu.quaternion;
        rl.obs.dof_pos=state.motor_state.q;
        rl.obs.dof_vel=state.motor_state.dq;
        rl.obs.actions=rl.Forward();
    }

    // 200 Hz 按参考里程跟踪四轮，未发令不得起摆，未落稳不得跳步。
    double limit=3.55;
    if (step_<16) {
        const auto& k=knots[order[step_]/4][order[step_]%4];
        limit=active_ ? k.end : k.begin;
    }
    double x=braking(std::max(0.,travel_));
    double next=std::min(travel_+speed*dt,limit);
    stalled_=(next==travel_) ? stalled_+1 : 0;
    travel_=next;
    double ahead=braking(std::max(0.,travel_));
    rl.stones_progress=x;
    double sx=0., sy=0.;
    for (int i=2; i<4; ++i) for (int j=0; j<4; ++j) {
        double w=std::max(0.,1.-std::abs(x-knots[i][j].begin-.02)/.19);
        sx+=.05*w;
        sy+=side[i]*(lateral_shift + (i==2 && j==3 ? exit_shift : 0.))*w;
    }
    for (int i=0; i<2; ++i) {
        double w=std::max(0.,1.-std::abs(x-knots[i][0].begin-.03)/.12);
        sx-=.018*w;
        sy+=side[i]*.018*w;
    }
    Four lift, px, vx, load, deficit=Four::Zero(), spare=Four::Zero();
    V force[4];
    Eigen::Matrix<double,3,4> balance;
    for (int i=0; i<4; ++i) {
        double tmp;
        px[i]=path(i,x,lift[i]);
        vx[i]=(path(i,ahead,tmp)-px[i])/dt;
        double dx=px[i]-x, swing=std::min(1.,4*lift[i]);
        V goal(dx+side[i]*.21*yaw*swing-(1-swing)*sx,
               side[i]*.202+base.y()*(.5-1.5*swing)-swing*dx*yaw+(1-swing)*sy,
               -.17+.075*lift[i]+.30*(dx*gravity.x()+side[i]*.21*gravity.y()));
        force[i]=(rotation*goal-rel[i]).cwiseProduct(V(1000,1000,1300));
        balance.col(i)=V(1.,rel[i].x()-.025,rel[i].y());
    }
    auto weighted=balance.transpose().eval();
    for (int i=0; i<4; ++i) weighted.row(i)*=std::max(.001,1.-5*lift[i]);
    V wrench(171.,std::clamp(2.*d->qvel[4],-15.,15.),std::clamp(-10.*gravity.y(),-15.,15.));
    load=weighted*(balance*weighted+.001*M::Identity()).ldlt().solve(wrench);
    const bool landing=active_ && step_<16 && x>=knots[order[step_]/4][order[step_]%4].end-.001;
    const double preload=28.+(active_ && order[step_]/4<2 ? 5. : 0.);
    double omega[4];
    bool stance[4];
    for (int i=0; i<4; ++i) {
        double vel[6];
        mj_objectVelocity(m,d,mjOBJ_BODY,feet_[i],vel,0);
        omega[i]=vel[1]-side[i]*state.motor_state.dq[12+(i^1)];
        double h=feet[i].z()-.2765;
        load[i]=std::clamp(load[i],0.,111.);
        if (lift[i]==0.) {
            if (i<2 && x>=.32)
                load[i]+=std::clamp((h-.002)/.004,0.,1.)*std::clamp(1000*(h-.003+.006*vel[5]),0.,35.);
            load[i]+=std::clamp(1000*(h-.001)+contact_d*vel[5],0.,45.);
        }
        stance[i]=(lift[i]==0. && lift.maxCoeff()>0.) || (landing && order[step_]/4!=i);
        if (stance[i]) {
            deficit[i]=std::clamp(preload-load[i]+force[i].z(),0.,55.);
            spare[i]=std::max(0.,load[i]-force[i].z()-preload);
        }
    }
    load+=deficit-support_share*deficit.sum()*spare/std::max(10.,spare.sum());
    out.kp=kp_;
    out.kd=kd_;
    std::fill(out.dq.begin(),out.dq.end(),0.f);
    std::fill(out.tau.begin(),out.tau.end(),0.f);
    parked_=travel_>3.52;
    for (int i=0; i<4; ++i) {
        double jac[3*22];
        mj_jacBody(m,d,jac,nullptr,feet_[i]);
        // 训练动作次序为 FR、FL、RR、RL。雅可比转置映射轮端力，无关节位置逆解。
        int leg=i^1;
        for (int j=3*leg; j<3*leg+3; ++j) {
            int v=m->jnt_dofadr[joints_[j]];
            V column(jac[v],jac[22+v],jac[44+v]);
            double torque=d->qfrc_bias[v]-column.z()*load[i]+std::clamp(column.dot(force[i]),-15.,15.)
                          -.38*state.motor_state.dq[j];
            double q=state.motor_state.q[j]+torque/25.+.015*std::tanh(rl.obs.actions[j]*scale_[j]/.15);
            if (!parked_) hold_[j]=.93*hold_[j]+.07*q;
            out.q[j]=parked_ ? hold_[j] : q;
        }
        int j=12+leg;
        double roll=side[i]*(yaw*2.6+d->qvel[5]*.14)+std::clamp(vx[i],0.,.42)
                    +9*(px[i]-feet[i].x())+2*(x-base.x());
        double wheel=side[i]*(roll/radius-omega[i])+.04*std::clamp(rl.obs.actions[j]*scale_[j],-5.f,5.f);
        out.dq[j]=parked_ ? 0. : std::clamp(wheel,-12.,12.);
    }
}
