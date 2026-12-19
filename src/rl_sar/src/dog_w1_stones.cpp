#include "dog_w1_stones.hpp"
#include <Eigen/Dense>
#include <filesystem>
#include <cstring>

namespace
{
using V = Eigen::Vector3d;
using M = Eigen::Matrix3d;
using Four = Eigen::Vector4d;
constexpr double speed = .325, dt = .005, radius = .0765;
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
    auto meta = YAML::LoadFile((root/"dog_w1/stones_residual/policy_metadata.json").string());
    const auto scan = meta["terrain_scan"];
    if (meta["history_order"].as<std::string>() != "oldest_to_latest" ||
        meta["num_actor_obs"].as<int>() != 354 || meta["num_actions"].as<int>() != 16 ||
        scan["local_elevation_shape"].as<std::vector<int>>() != std::vector<int>{4,96,64} ||
        scan["exported_inputs"].as<std::vector<std::string>>() !=
            std::vector<std::string>{"obs_history","local_elevation","stone_centers","foot_plan"})
        throw std::runtime_error("stones_residual 导出接口不匹配");
    rl.stones_centers.clear();
    for (auto row : meta["elevation_contract"]["fixed_tops_m"])
        for (auto v : row) rl.stones_centers.push_back(v.as<float>());
    rl.stones_target.assign(8, 0.f);
    rl.stones_grid.assign(4*96*64, 0.f);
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
    lidar_ = mj_name2id(model_.get(), mjOBJ_SITE, "mid360");
    if (lidar_ < 0) throw std::runtime_error("缺少 mid360 外参");
}

// 定位使用起台坐标系。仿真用同一份 MJCF 重建接触，实机只接受外部轮载。
void DogW1Stones::Read(RL& rl, const rclcpp::Time& now)
{
    rl.stones_ready = false;
    const auto clock = Clock::now();
    Odom::ConstSharedPtr odom;
    Image::ConstSharedPtr grid;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!odom_ || clock-pose_received_ > std::chrono::milliseconds(100)) return;
        odom = odom_;
        grid = grid_;
        if (grid && clock-grid_received_ > std::chrono::milliseconds(300)) return;
        if (!sim_) {
            if (!forces_ || forces_->data.size()!=4 || clock-load_received_ > std::chrono::milliseconds(50)) return;
            for (int i=0; i<4; ++i) {
                load_[i] = forces_->data[i];
                if (!std::isfinite(load_[i]) || load_[i] < 0.) return;
            }
        }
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
        d->qfrc_applied[m->jnt_dofadr[j]] = sim_ ? motor.tau_est[i] : 0.;
    }
    mj_forward(m,d);
    if (sim_) {
        std::fill_n(load_,4,0.);
        for (int j=0; j<d->ncon; ++j) {
            const auto& c = d->contact[j];
            if (c.geom[0]<0 || c.geom[1]<0) continue;
            double f[6];
            mj_contactForce(m,d,j,f);
            double z = f[0]*c.frame[2]+f[1]*c.frame[5]+f[2]*c.frame[8];
            for (int i=0; i<4; ++i) {
                if (m->geom_bodyid[c.geom[0]]==feet_[i]) load_[i] -= z;
                if (m->geom_bodyid[c.geom[1]]==feet_[i]) load_[i] += z;
            }
        }
    }
    auto& g = rl.stones_grid;
    constexpr int cells=96*64;
    if (grid) {
        double t = (now-rclcpp::Time(grid->header.stamp)).seconds();
        if (t<-.02 || t>.30 || grid->header.frame_id!="base_yaw_forward_left_up" ||
            grid->encoding!="32FC4" || grid->is_bigendian || grid->height!=96 || grid->width!=64 ||
            grid->step<1024 || grid->data.size()!=96ull*grid->step) return;
        for (int i=0; i<cells; ++i) {
            float v[4];
            std::memcpy(v, grid->data.data()+i/64*grid->step+i%64*16,16);
            if ((v[1]!=0 && v[1]!=1) || !(v[2]>=0 && v[2]<=1) || !(std::abs(v[3])<=1) ||
                (v[1] && !std::isfinite(v[0]))) return;
            for (int k=0; k<4; ++k) g[k*cells+i] = k==0 && !v[1] ? 0 : v[k];
        }
    } else {
        if (rl.lidar_elevation.size()!=4608) return;
        // 兼容旧 MID360 图。旧列向右，训练列向左。未知区不外推高度。
        const auto* r = d->site_xmat+9*lidar_;
        const auto* b = d->xmat+9*m->jnt_bodyid[0];
        double yaw=std::atan2(b[3],b[0]), angle=std::atan2(r[3],r[0]);
        V offset=Eigen::Map<V>(d->site_xpos+3*lidar_)-Eigen::Map<V>(d->qpos);
        int sum[97][65]{};
        for (int i=0; i<96; ++i) for (int j=0; j<64; ++j) {
            double x=(i+.5)*.025-.8, y=(j+.5)*.025-.8;
            double dx=cos(yaw)*x-sin(yaw)*y-offset.x(), dy=sin(yaw)*x+cos(yaw)*y-offset.y();
            int a=std::lround((cos(angle)*dx+sin(angle)*dy+1.175)/.05);
            int bcol=std::lround((sin(angle)*dx-cos(angle)*dy+1.175)/.05);
            int id=i*64+j, old=a*48+bcol;
            bool valid=a>=0 && a<48 && bcol>=0 && bcol<48 && rl.lidar_elevation[2304+old]>.5f;
            g[id]=valid ? rl.lidar_elevation[old]+offset.z() : 0.;
            g[cells+id]=valid;
            g[2*cells+id]=valid ? 1.f/3 : 0.f;
            sum[i+1][j+1]=sum[i][j+1]+sum[i+1][j]-sum[i][j]+(valid && g[id]+base.z()>.165);
        }
        for (int i=0; i<96; ++i) for (int j=0; j<64; ++j) {
            int score=0;
            for (int k : {1,2,3}) {
                int a=std::max(i-k,0), b1=std::min(i+k+1,96), c=std::max(j-k,0), e=std::min(j+k+1,64);
                int n=sum[b1][e]-sum[a][e]-sum[b1][c]+sum[a][c];
                score += (n>=.88*(2*k+1)*(2*k+1))-(n==0);
            }
            g[3*cells+i*64+j]=score/3.f;
        }
    }
    rl.stones_ready = std::any_of(g.begin()+cells,g.begin()+2*cells,[](float v){return v>.5f;});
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
        step_=stable_=settled_=stalled_=0;
        active_=air_=parked_=false;
        start_=std::clamp(base.x(),0.,.30);
        travel_=start_-.22*speed;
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
    // 50 Hz 维护单步指令和本体历史。支撑判定按 FL、FR、RL、RR 排列。
    bool infer=(rl.episode_length_buf++ % 4 == 0);
    if (active_ && load_[order[step_]/4]<=2.) air_=true;
    if (infer) {
        auto& target=rl.stones_target;
        std::fill(target.begin(),target.end(),0.f);
        bool all=std::all_of(load_,load_+4,[](double f){return f>2.;});
        settled_=all ? std::min(settled_+1,3) : 0;
        if (step_<16) {
            int leg=order[step_]/4, n=order[step_]%4;
            const auto& k=knots[leg][n];
            bool on_goal=n==3 ? (feet[leg].x()>2.53 && feet[leg].x()<3.67 && std::abs(feet[leg].y())<.57)
                               : std::abs(feet[leg].x()-k.to)<.08;
            stable_=(active_ && air_ && on_goal && travel_>=k.end-.001 && load_[leg]>2.) ? stable_+1 : 0;
            if (stable_>=3) {
                ++step_;
                active_=air_=false;
                stable_=0;
                settled_=std::min(settled_,2);
            } else {
                if (!active_ && base.x()>=k.begin-.14 && settled_>=3) active_=true;
                if (active_) {
                    double dx=k.to-base.x(), dy=side[leg]*.20-base.y();
                    target[leg]=target[7]=1.f;
                    target[4]=cos(yaw)*dx+sin(yaw)*dy;
                    target[5]=cos(yaw)*dy-sin(yaw)*dx;
                    target[6]=.20-base.z();
                }
            }
        }
        double vx=step_>=15 ? std::clamp((2.95-base.x())*.9,.08,speed) : speed;
        if (step_==16 && base.x()>=2.8) vx=0.;
        rl.obs.commands={float(vx),0.f,0.f};
        rl.obs.ang_vel=state.imu.gyroscope;
        rl.obs.base_quat=state.imu.quaternion;
        rl.obs.dof_pos=state.motor_state.q;
        rl.obs.dof_vel=state.motor_state.dq;
        rl.obs.actions=rl.Forward();
    }

    // 200 Hz 按里程跟踪四轮，未发令不得起摆，未落稳不得跳步。
    double limit=3.55;
    if (step_<16) {
        const auto& k=knots[order[step_]/4][order[step_]%4];
        limit=active_ ? k.end : k.begin;
    }
    double x=braking(std::max(start_,travel_));
    double next=std::min(travel_+speed*dt,limit);
    stalled_=(next==travel_) ? stalled_+1 : 0;
    travel_=next;
    double ahead=braking(std::max(start_,travel_));
    rl.stones_progress=x;
    double sx=0., sy=0.;
    for (int i=2; i<4; ++i) for (int j=0; j<4; ++j) {
        double w=std::max(0.,1.-std::abs(x-knots[i][j].begin-.02)/.19);
        sx+=.05*w;
        sy+=side[i]*((i==2 && j==3) ? .085 : .05)*w;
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
    const bool landing=active_ && stable_==0 && x>=knots[order[step_]/4][order[step_]%4].end-.001;
    const double preload=23.+(active_ && order[step_]/4<2 ? 5. : 0.);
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
            load[i]+=std::clamp(1000*(h-.001)+12*vel[5],0.,45.);
        }
        stance[i]=(lift[i]==0. && lift.maxCoeff()>0.) || (landing && order[step_]/4!=i);
        if (stance[i]) {
            deficit[i]=std::clamp(preload-load[i]+force[i].z(),0.,55.);
            spare[i]=std::max(0.,load[i]-force[i].z()-preload);
        }
    }
    load+=deficit-.78*deficit.sum()*spare/std::max(10.,spare.sum());
    out.kp=kp_;
    out.kd=kd_;
    std::fill(out.dq.begin(),out.dq.end(),0.f);
    std::fill(out.tau.begin(),out.tau.end(),0.f);
    parked_=travel_>3.52;
    for (int i=0; i<4; ++i) {
        if (stance[i]) load[i]+=.5*std::clamp(18.-load_[i],0.,40.);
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
