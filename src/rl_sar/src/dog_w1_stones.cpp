#include "dog_w1_stones.hpp"
#include <Eigen/Dense>
#include <filesystem>

namespace
{
using V = Eigen::Vector3d;
using M = Eigen::Matrix3d;
using Four = Eigen::Vector4d;
constexpr double start_x = .20, stop_x = 2.97;
constexpr double speed = .22, dt = .005, radius = .0765;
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

// 启动区 2 局部坐标。与 gap_layout.py 同序，列为时间、机身 x、四轮 x。
constexpr double gap_path[][6] = {
    {0.,0.,.257,.257,-.257,-.257}, {.28,0.,.257,.257,-.257,-.257},
    {1.44,.255,.34,.35,.14,.08}, {1.94,.315,.835,.35,.14,.08},
    {2.28,.34,.84,.35,.16,.12}, {2.78,.39,.86,.82,.16,.12},
    {4.18,.77,1.04,1.,.34,.34}, {4.68,.82,1.04,1.,.81,.34},
    {5.02,.855,1.08,1.075,.81,.34}, {5.52,.905,1.08,1.075,.81,.82},
    {6.72,1.16,1.417,1.417,.903,.903}
};
// 不改训练步序和轮心落点。首步抬高机身给右后大腿留空，末步前移重心避免小腿蹭沟沿。
constexpr double gap_shift[] = {.005,-.02,.04,.155};

double gapReference(double time, int column)
{
    for (int i=1; i<=10; ++i) {
        const auto &a=gap_path[i-1], &b=gap_path[i];
        if (time<=b[0]) {
            const double u=(time-a[0])/(b[0]-a[0]);
            return a[column]+(b[column]-a[column])*u*u*(3.-2.*u);
        }
    }
    return gap_path[10][column];
}

double braking(double travel)
{
    double b = std::clamp(travel - (stop_x-.10), 0., .20);
    return std::clamp(travel, start_x, stop_x+.10) - b*b/.40;
}

double path(int leg, double x, double& lift)
{
    double t = start_x, a = start_x + (leg < 2 ? .257 : -.257);
    lift = 0.;
    for (const auto& k : knots[leg]) {
        if (x < k.begin) {
            double u = (x-t)/(k.begin-t);
            return a + (k.from-a)*u - (leg >= 2 && t > start_x ? .14*u*(1-u) : 0.);
        }
        if (x <= k.end) {
            double u = (x-k.begin)/(k.end-k.begin);
            lift = 16*u*u*(1-u)*(1-u);
            return k.from + (k.to-k.from)*u*u*(3-2*u);
        }
        t = k.end;
        a = k.to;
    }
    constexpr double curve[] = {.40,.20,.16,0.};
    double u = (x-t)/(stop_x-t);
    return a + ((leg < 2 ? 3.19 : 2.72)-a)*u - curve[leg]*u*(1-u);
}
}

void DogW1Stones::Init(RL& rl, bool sim, bool gap_frame)
{
    sim_ = sim;
    gap_frame_ = gap_frame;
    const auto root = std::filesystem::path(POLICY_DIR);
    for (int gap=int(gap_frame); gap<=int(sim || gap_frame); ++gap) {
        auto meta = YAML::LoadFile((root/"dog_w1"/(gap ? "gap" : "stones")/"policy_metadata.json").string());
        const auto scan = meta["terrain_scan"];
        const auto layout=meta["elevation_contract"];
        if (!gap && (layout["platform_centers_x_m"].as<std::vector<double>>() != std::vector<double>{start_x,2.90}
                     || layout["platform_size_m"].as<double>() != .80))
            throw std::runtime_error("六桩权重的起台和终台与规划器不符");
        if (meta["history_order"].as<std::string>() != "oldest_to_latest" ||
            meta["num_actor_obs"].as<int>() != 354 || meta["num_actions"].as<int>() != 16 ||
            scan["full_elevation_shape"].as<std::vector<int>>() != (gap ? std::vector<int>{73,45} : std::vector<int>{86,24}) ||
            scan[gap ? "gap_edges_shape" : "stone_centers_shape"].as<std::vector<int>>() != std::vector<int>{gap ? 2 : 6,3} ||
            scan["embedded_constants"].as<std::vector<std::string>>() !=
                std::vector<std::string>{"full_elevation",gap ? "gap_edges" : "stone_centers"} ||
            scan["exported_inputs"].as<std::vector<std::string>>() !=
                std::vector<std::string>{"obs_history","map_pose","single_target"} ||
            meta["elevation_contract"]["map_pose"].as<std::vector<std::string>>() !=
                std::vector<std::string>{"base_x_m","base_y_m","base_z_m","cos_yaw","sin_yaw"})
            throw std::runtime_error(gap ? "gap 导出接口不匹配" : "stones 导出接口不匹配");
    }
    rl.stones_map_pose.assign(5, 0.f);
    rl.stones_target.assign(8, 0.f);
    char error[1024]{};
    auto file = root.parent_path()/"src/rl_sar_zoo/dog_w1_description/mjcf/dog_w1.xml";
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
    rl.stones_ready = rl.gap_ready = false;
    const auto clock = Clock::now();
    Odom::ConstSharedPtr odom;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!odom_ || clock-pose_received_ > std::chrono::milliseconds(sim_ ? 100 : 20)) return;
        odom = odom_;
    }
    const auto age = (now-rclcpp::Time(odom->header.stamp)).seconds();
    if (sim_) {
        if (age < -.02 || age > .1 || odom->header.frame_id!="odom") return;
    } else if (age < -.002 || age > .020 || odom->child_frame_id!="base" ||
               odom->header.frame_id!=(gap_frame_ ? "gap_start" : "stones_start")) return;
    UpdatePose(rl, *odom, sim_ ? 0. : std::max(0.,age));
}

void DogW1Stones::UpdatePose(RL& rl, const Odom& odom, double age)
{
    rl.stones_ready = rl.gap_ready = false;
    const auto& pos = odom.pose.pose.position;
    const auto& q = odom.pose.pose.orientation;
    const auto& vel = odom.twist.twist.linear;
    Eigen::Quaterniond rot(q.w,q.x,q.y,q.z);
    if (!(std::abs(rot.norm()-1.) < .05)) return;
    rot.normalize();
    const bool gap = sim_ ? pos.x < -4. : gap_frame_;
    V base(pos.x,pos.y,pos.z);
    if (sim_) base -= gap ? V(-6.,-2.,0.) : V(2.98,1.9,0.);
    // stones_start 仍按起台中心提供，训练图纸的原点在其后方 20 cm。
    else if (!gap) base.x() += start_x;
    V velocity(vel.x,vel.y,vel.z);
    if (!sim_) {
        // 雷达前端已经预测至 IMU 采样时间。仅外推从该时间到本次控制的余量。
        const auto& w=odom.twist.twist.angular;
        V omega(w.x,w.y,w.z);
        if (!omega.allFinite() || !(age>=0. && age<=.020)) return;
        velocity = rot * velocity;
        base += velocity*age;
        double rate=omega.norm();
        if (rate>1e-8) rot=rot*Eigen::AngleAxisd(rate*age,omega/rate);
    }
    if (!base.allFinite() || !velocity.allFinite() || std::abs(base.y())>.25 || base.z()<.28 || base.z()>.75) return;
    const bool running = rl.rl_init_done && rl.config_name==(gap ? "gap" : "stones") && rl.episode_length_buf>0;
    if (!running && (std::abs(base.x()-(gap ? 0. : start_x))>.08 || std::abs(base.y())>.09 ||
                     std::abs((rot*V::UnitX()).y())>.18 || (rot*V::UnitX()).x()<.9)) return;
    auto* m = model_.get();
    auto* d = data_.get();
    Eigen::Map<V>(d->qpos) = base;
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
    rl.gap_ready = gap;
    rl.stones_ready = !gap;
}

void DogW1Stones::Run(RL& rl)
{
    const bool gap = rl.config_name=="gap";
    const double time = dt*rl.episode_length_buf;
    auto& out = rl.robot_command.motor_command;
    const auto& state = rl.robot_state;
    auto* m = model_.get();
    auto* d = data_.get();
    V base=Eigen::Map<V>(d->qpos);
    M rotation=Eigen::Quaterniond(d->qpos[3],d->qpos[4],d->qpos[5],d->qpos[6]).toRotationMatrix();
    double yaw=std::atan2(rotation(1,0),rotation(0,0));
    V gravity=-rotation.row(2).transpose();
    if (!rl.episode_length_buf) {
        step_=settled_=stalled_=0;
        active_=parked_=false;
        travel_=start_x-.22*speed;
        shift_x_=shift_y_=0.;
        rl.history_obs.clear();
        rl.obs.actions.assign(16,0.f);
        rl.stones_target.assign(8,0.f);
        scale_=rl.params.Get<std::vector<float>>("action_scale");
        kp_=rl.params.Get<std::vector<float>>("rl_kp");
        kd_=rl.params.Get<std::vector<float>>("rl_kd");
        std::copy_n(state.motor_state.q.begin(),12,hold_.begin());
    }
    // 只接受直行授权，零速和异常输入均不得推进里程或沿用轮速指令。
    if (!(gap ? rl.gap_ready : rl.stones_ready) || !(rl.control.x>.05 && std::abs(rl.control.y)<.1 && std::abs(rl.control.yaw)<.1) ||
        parked_ || stalled_>800) {
        // 等待前进授权时延续站立或平地控制器的最后一帧腿部 PD 目标。
        // 强行切回默认腿姿会推动轮子，导致机身滑出起台定位窗口。
        if (!rl.episode_length_buf) std::copy_n(kd_.begin()+12,4,out.kd.begin()+12);
        std::fill(out.dq.begin(),out.dq.end(),0.f);
        std::fill(out.tau.begin(),out.tau.end(),0.f);
        return;
    }

    V feet[4], rel[4];
    for (int i=0; i<4; ++i) {
        feet[i]=Eigen::Map<V>(d->xpos+3*feet_[i]);
        rel[i]=feet[i]-base;
    }
    // 50 Hz 维护单步指令和本体历史。沟壑按时间换步，梅花桩按里程与落地等待换步。
    bool infer=(rl.episode_length_buf++ % 4 == 0);
    if (infer) {
        // 位置使用各自图纸坐标系，z 从地面量起。定位与落点共用同一帧机身姿态。
        rl.stones_map_pose={float(base.x()),float(base.y()),float(base.z()),float(cos(yaw)),float(sin(yaw))};
        auto& target=rl.stones_target;
        std::fill(target.begin(),target.end(),0.f);
        double vx=0.;
        if (gap) {
            active_=false;
            vx=time<6.725 ? .20 : 0.;
            for (int i=0; i<4; ++i) {
                const auto begin=gap_path[2+2*i][0];
                if (time<begin-.15 || time>=begin+.62) continue;
                step_=i;
                active_=true;
                double dx=gap_path[3+2*i][2+i]-base.x(), dy=side[i]*.202-base.y();
                target[i]=target[7]=1.f;
                target[4]=cos(yaw)*dx+sin(yaw)*dy;
                target[5]=cos(yaw)*dy-sin(yaw)*dx;
                target[6]=.36-base.z();
            }
        } else {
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
                if (travel_>=start_x && base.x()>=k.begin-.14) active_=true;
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
            vx=base.x()>2.95 ? 0. : speed;
            if (step_>=15) {
                vx=std::min(vx,std::max((2.95-base.x())*.9,.08));
                if (step_>=16 && base.x()>=2.8) vx=0.;
            }
        }
        rl.obs.commands={float(vx),0.f,0.f};
        rl.obs.ang_vel=state.imu.gyroscope;
        rl.obs.base_quat=state.imu.quaternion;
        rl.obs.dof_pos=state.motor_state.q;
        rl.obs.dof_vel=state.motor_state.dq;
        rl.obs.actions=rl.Forward();
    }

    // 200 Hz 跟踪四轮参考，沟壑按时间插值，梅花桩按参考里程推进。
    double x, ahead, sx=0., sy=0., sz=0.;
    if (gap) {
        x=gapReference(time,1);
        ahead=time+dt;
        for (int i=0; i<4; ++i) {
            double w=std::max(0.,1.-std::abs(time-gap_path[2+2*i][0]-.25)/.55);
            sx+=gap_shift[i]*w;
            sy+=side[i]*(i==0 ? .035 : .065)*w;
            if (i==0) sz=.035*w;
        }
    } else {
        double limit=stop_x+.50;
        if (step_<16) {
            const auto& k=knots[order[step_]/4][order[step_]%4];
            limit=active_ ? k.end : k.begin;
        }
        x=braking(travel_);
        // 后腿离开起台前抬高机身，避免大腿擦过台沿，之后平滑恢复。
        sz=.022*std::clamp((1.-x)/.20,0.,1.);
        double next=std::min(travel_+speed*dt,limit);
        stalled_=(next==travel_) ? stalled_+1 : 0;
        travel_=next;
        ahead=braking(travel_);
        for (int i=2; i<4; ++i) for (int j=0; j<4; ++j) {
            double w=std::max(0.,1.-std::abs(x-knots[i][j].begin-.017)/.222);
            // 左后轮首次离开起台前提高前轮载荷，降低高低桩交接时的弹跳。
            sx+=(i==2 && j==0 ? .035 : .029)*w;
            sy+=side[i]*(.040 + (i==2 && j==3 ? .008 : 0.))*w;
        }
        for (int i=0; i<2; ++i) {
            double w=std::max(0.,1.-std::abs(x-knots[i][0].begin-.03)/.12);
            sx-=.032*w;
            sy+=side[i]*.022*w;
        }
        // 沿原换步表向支撑侧移重心。用平滑窗口覆盖离地到回落，低通消除换腿时的参考跳变。
        if (active_ && step_<16) {
            const int leg=order[step_]/4;
            const auto& k=knots[leg][order[step_]%4];
            const double u=(x-k.begin)/(k.end-k.begin);
            double w=std::clamp(1.-(std::abs(u-.385)-.35)/.285,0.,1.);
            w=w*w*(3.-2.*w);
            sx+=(leg<2 ? -.002 : .017)*w;
            // 末次右后轮上终台时向左前方移重心，给对角支撑轮留余量。
            if (step_==15) {
                sx+=.008*w;
                sy-=.008*w;
            }
            sy+=side[leg]*(leg<2 ? .024 : .044)*w;
        }
        shift_x_+=.16*(sx-shift_x_);
        shift_y_+=.16*(sy-shift_y_);
        sx=shift_x_;
        sy=shift_y_;
    }
    rl.stones_progress=x;
    Four lift, px, vx, load, deficit=Four::Zero(), spare=Four::Zero();
    V force[4];
    Eigen::Matrix<double,3,4> balance;
    for (int i=0; i<4; ++i) {
        if (gap) {
            const double u=std::clamp((time-gap_path[2+2*i][0])/.5,0.,1.);
            lift[i]=4.*u*(1.-u);
            px[i]=gapReference(time,2+i);
            vx[i]=(gapReference(ahead,2+i)-px[i])/dt;
        } else {
            double tmp;
            px[i]=path(i,x,lift[i]);
            vx[i]=(path(i,ahead,tmp)-px[i])/dt;
            // 同侧两轮短时共桩，依据轮心前后距离修正滚动和阻抗，保留原换步表。
            double spacing=feet[i%2].x()-feet[i%2+2].x();
            px[i]+=(i<2 ? 1. : -1.)*std::clamp(1.4*(.19-spacing),0.,.025);
        }
        double dx=px[i]-x, swing=std::min(1.,4*lift[i]);
        V goal(dx+side[i]*.21*yaw*swing-(1-swing)*sx,
               side[i]*.202+base.y()*(.5-1.5*swing)-swing*dx*yaw+(1-swing)*sy,
               -.17+(gap ? .075 : (i<2 ? .072 : .061))*lift[i]-sz+(gap ? .38 : .47)*(dx*gravity.x()+side[i]*.21*gravity.y()));
        force[i]=(rotation*goal-rel[i]).cwiseProduct(gap ? V(1000,1000,1300) : V(1000,930,1425));
        balance.col(i)=V(1.,rel[i].x()-(gap ? .025 : -.005),rel[i].y());
    }
    auto weighted=balance.transpose().eval();
    for (int i=0; i<4; ++i) weighted.row(i)*=std::max(.001,1.-(gap ? 5. : 2.2)*lift[i]);
    const double roll_moment=gap ? -10.*gravity.y() : 18.*gravity.y()-.36*d->qvel[3];
    V wrench(171.,std::clamp((gap ? 2. : 3.8)*d->qvel[4],-15.,15.),std::clamp(roll_moment,-15.,15.));
    load=weighted*(balance*weighted+.001*M::Identity()).ldlt().solve(wrench);
    const int requested=active_ ? (gap ? step_ : order[step_]/4) : -1;
    // 预压只依据参考抬轮相位和模型载荷，交接期间也保持另外三轮的支撑裕量。
    const double phase=lift.maxCoeff();
    const double preload=gap ? 24.+(active_ && requested<2 ? 5. : 0.)
                             : 25.+(requested<2 ? -1.5 : 1.)*std::min(1.,12.*phase);
    double omega[4];
    bool stance[4];
    for (int i=0; i<4; ++i) {
        double vel[6];
        mj_objectVelocity(m,d,mjOBJ_BODY,feet_[i],vel,0);
        omega[i]=vel[1]-side[i]*state.motor_state.dq[12+(i^1)];
        double h=feet[i].z()-(gap ? .4365 : .2765);
        load[i]=std::clamp(load[i],0.,111.);
        if (lift[i]==0.) {
            if (i<2 && (gap || x>=.32))
                load[i]+=std::clamp((h-.002)/.004,0.,1.)*std::clamp(1000*(h-.003+.006*vel[5]),0.,35.);
            load[i]+=std::clamp(1000*(h-.001)+(gap ? 20. : 16.)*vel[5],0.,45.);
        }
        stance[i]=lift[i]==0. && (phase>0. || (requested!=i && (!gap || active_)));
        if (stance[i]) {
            deficit[i]=std::clamp(preload-load[i]+force[i].z(),0.,55.);
            spare[i]=std::max(0.,load[i]-force[i].z()-preload);
        }
    }
    load+=deficit-(gap ? .85 : 1.05)*deficit.sum()*spare/std::max(10.,spare.sum());
    // 以估算的竖向支撑力限制水平分量，避免移重心时轻载的对角轮横滑、弹跳。
    if (!gap) for (int i=0; i<4; ++i) if (stance[i]) {
        const double limit=.30*std::max(0.,load[i]-force[i].z());
        force[i].x()=std::clamp(force[i].x(),-limit,limit);
        force[i].y()=std::clamp(force[i].y(),-limit,limit);
    }
    out.kp=kp_;
    out.kd=kd_;
    std::fill(out.dq.begin(),out.dq.end(),0.f);
    std::fill(out.tau.begin(),out.tau.end(),0.f);
    parked_=gap ? time>=6.725 : travel_>stop_x+.47;
    for (int i=0; i<4; ++i) {
        double jac[3*22];
        mj_jacBody(m,d,jac,nullptr,feet_[i]);
        // 训练动作次序为 FR、FL、RR、RL。雅可比转置映射轮端力，无关节位置逆解。
        int leg=i^1;
        for (int j=3*leg; j<3*leg+3; ++j) {
            int v=m->jnt_dofadr[joints_[j]];
            V column(jac[v],jac[22+v],jac[44+v]);
            double torque=d->qfrc_bias[v]-column.z()*load[i]+std::clamp(column.dot(force[i]),-15.,15.)
                          -(gap ? .38 : .53)*state.motor_state.dq[j];
            double q=state.motor_state.q[j]+torque/25.+.015*std::tanh(rl.obs.actions[j]*scale_[j]/.15);
            if (!parked_) hold_[j]=.93*hold_[j]+.07*q;
            out.q[j]=parked_ ? hold_[j] : q;
        }
        int j=12+leg;
        double roll=side[i]*(yaw*2.6+d->qvel[5]*.14)+std::clamp(vx[i],0.,.42)
                    +9*(px[i]-feet[i].x())+2*(x-base.x());
        double wheel=side[i]*(roll/radius-omega[i])+.04*std::clamp(rl.obs.actions[j]*scale_[j],-5.f,5.f);
        out.dq[j]=parked_ ? 0. : std::clamp(wheel,gap ? -16. : -12.,gap ? 16. : 12.);
    }
}
