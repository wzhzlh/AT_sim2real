// DogW1 单进程闭环验收。只在重置时设置自由基座，之后仅向 MuJoCo 提交电机力矩。
#include "rl_sim_ros2_control.hpp"
#include <filesystem>
#include <fstream>
#include <random>
#include <thread>
#include <iomanip>
#include <deque>
#include <cstring>
#include <cstdlib>
#include <rosgraph_msgs/msg/clock.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <Eigen/Geometry>

int main(int argc, char** argv)
{
    // 保留原沟壑命令，--stones 复用相同的动力学闭环和日志格式。
    const bool stones=argc>1 && std::string(argv[1])=="--stones";
    if (stones) {--argc; ++argv;}
    // 以起台为原点模拟 200 Hz 外部定位。延迟按控制周期计，使用采样时刻的机体系速度。
    const bool external=argc>2 && std::string(argv[1])=="--odom-delay";
    const int delay=external ? std::stoi(argv[2]) : 0;
    if (delay<0 || delay>20) return 2;
    if (external) {argc-=2; argv+=2;}
    const bool lio=argc>1 && std::string(argv[1])=="--lio";
    if (lio) {--argc; ++argv;}
    const bool realtime=lio && argc>1 && std::string(argv[1])=="--realtime";
    if (realtime) {--argc; ++argv;}
    // 只改变整帧打包时长，保留每 5 ms 的射线数、时间戳和整帧丢失概率。
    const bool set_hz=lio && argc>2 && std::string(argv[1])=="--cloud-hz";
    const int cloud_hz=set_hz ? std::stoi(argv[2]) : 20;
    if (set_hz) {argc-=2; argv+=2;}
    if (cloud_hz!=20 && cloud_hz!=25 && cloud_hz!=50) return 2;
    const int slots=200/cloud_hz;
    const bool perturb=argc>1 && std::string(argv[1])=="--perturb";
    if (perturb) {--argc; ++argv;}
    const bool sensor=argc>3 && std::string(argv[1])=="--sensor";
    const double range_mm=sensor ? std::stod(argv[2]) : 0.;
    const double dropout=sensor ? std::stod(argv[3]) : 0.;
    if (sensor) {
        if (!lio || !(range_mm>=0. && range_mm<=100. && dropout>=0. && dropout<=1.)) return 2;
        argc-=3; argv+=3;
    }
    const bool mismatch=argc>4 && std::string(argv[1])=="--mismatch";
    const double offset_mm=mismatch ? std::stod(argv[2]) : 0.;
    const double height_mm=mismatch ? std::stod(argv[3]) : 0.;
    const double payload=mismatch ? std::stod(argv[4]) : 0.;
    if (mismatch) {
        if (!(std::abs(payload)<=2. && std::abs(offset_mm)<=30. && std::abs(height_mm)<=15.) ||
            (!stones && (offset_mm || height_mm))) return 2;
        argc-=4; argv+=4;
    }
    const int trials=argc>1 ? std::stoi(argv[1]) : 1;
    const unsigned seed=argc>2 ? std::stoul(argv[2]) : 4827;
    if (trials<1) return 2;
    // 分开采样，保持同种子的射线方向序列一致。
    std::mt19937 rng(seed), start_rng(seed+17), noise_rng(seed+23), loss_rng(seed+31);
    std::normal_distribution<double> noise;
    int lost=0, frames=0;
    std::uniform_real_distribution<double> jitter(-1.,1.);
    std::ofstream trace, estimates, contacts, raw_odom;
    const bool stress=argc>3 && std::string(argv[3])=="--stress";
    if (argc>3 && !stress) {
        trace.open(argv[3]);
        if (!trace) throw std::runtime_error("无法打开轨迹文件");
        trace<<std::setprecision(12);
        if (stones) {
            contacts.open(std::string(argv[3])+".support.csv");
            if (!contacts) throw std::runtime_error("无法打开支撑记录");
            contacts<<"trial,time,step,leg,raised,contact,loaded,fl_N,fr_N,rl_N,rr_N\n";
        }
        if (lio) {
            estimates.open(std::string(argv[3])+".pose.csv");
            if (!estimates) throw std::runtime_error("无法打开定位记录");
            estimates<<"time,true_x,true_y,true_z,true_yaw,policy_x,policy_y,policy_z,policy_yaw\n"<<std::setprecision(12);
        }
    }
    rl_sar::RLSimController rl;
    rl.robot_name="dog_w1";
    rl.config_name=stones ? "stones" : "gap";
    rl.ReadYaml("dog_w1","base.yaml");
    DogW1Stones planner;
    using Cloud=sensor_msgs::msg::PointCloud2;
    using Imu=sensor_msgs::msg::Imu;
    using Clock=rosgraph_msgs::msg::Clock;
    rclcpp::Node::SharedPtr node;
    rclcpp::Publisher<Cloud>::SharedPtr cloud_pub;
    rclcpp::Publisher<Imu>::SharedPtr imu_pub;
    rclcpp::Publisher<Clock>::SharedPtr clock_pub;
    using Odom=nav_msgs::msg::Odometry;
    rclcpp::Subscription<Odom>::SharedPtr odom_log;
    if (lio) {
        if (external || trials!=1 || stress || !std::getenv("ROS_DOMAIN_ID") ||
            std::string(std::getenv("ROS_DOMAIN_ID"))!="187" || !std::getenv("ROS_LOCALHOST_ONLY") ||
            std::string(std::getenv("ROS_LOCALHOST_ONLY"))!="1")
            throw std::runtime_error("--lio 仅支持本机隔离域 187 单回合，禁止叠加模拟里程计");
        rclcpp::init(0,nullptr);
        node=std::make_shared<rclcpp::Node>("dog_w1_lio_sim");
        planner.Subscribe(node,rl,false,!stones);
        // 独立记录原始里程计和源时间戳。在回放结束后对齐真值，不参与控制和时间外推。
        if (stones && trace.is_open()) {
            raw_odom.open(std::string(argv[3])+".odom.csv");
            if (!raw_odom) throw std::runtime_error("无法打开原始里程计记录");
            raw_odom<<"time,x,y,z\n"<<std::setprecision(12);
            odom_log=node->create_subscription<Odom>("/dog_w1/stones_odom",rclcpp::SensorDataQoS(),
                [&raw_odom](Odom::ConstSharedPtr msg) {
                    const auto& p=msg->pose.pose.position;
                    const auto ns=rclcpp::Time(msg->header.stamp).nanoseconds()-10000000000LL;
                    raw_odom<<ns*1e-9<<','<<p.x<<','<<p.y<<','<<p.z<<'\n';
                });
        }
        clock_pub=node->create_publisher<Clock>("/clock",10);
        imu_pub=node->create_publisher<Imu>("/livox/imu",100);
        cloud_pub=node->create_publisher<Cloud>("/livox/lidar",10);
    } else planner.Init(rl,!external,external && !stones);
    rl.InitRL("dog_w1/"+rl.config_name);
    rl.rl_init_done=true;
    auto names=rl.params.Get<std::vector<std::string>>("joint_names");
    auto initial=rl.params.Get<std::vector<float>>("default_dof_pos");
    auto limits=rl.params.Get<std::vector<float>>("torque_limits");
    auto file=std::filesystem::path(POLICY_DIR).parent_path()/"src/rl_sar_zoo/dog_w1_description/mjcf/scene.xml";
    char error[1024]{};
    std::unique_ptr<mjModel,decltype(&mj_deleteModel)> model(nullptr,mj_deleteModel);
    if (mismatch) {
        // 编译前改变碰撞体位置，确保包围盒和射线一致。策略内的静态地图不变。
        std::unique_ptr<mjSpec,decltype(&mj_deleteSpec)> spec(mj_parseXML(file.c_str(),nullptr,error,sizeof(error)),mj_deleteSpec);
        if (!spec) throw std::runtime_error(error);
        auto* base=mjs_findBody(spec.get(),"base");
        if (!base) throw std::runtime_error("找不到机身");
        base->mass+=payload;  // 在机身质心加减点质量
        if (stones) {
            auto* piles=mjs_findBody(spec.get(),"plum_piles");
            if (!piles) throw std::runtime_error("找不到梅花桩");
            int i=0;
            for (auto* child=mjs_firstChild(piles,mjOBJ_GEOM,0);child;child=mjs_nextChild(piles,child,0),++i) {
                if (i<1 || i>6) continue;
                auto* geom=mjs_asGeom(child);
                const int sign=i%2 ? 1 : -1;
                geom->pos[0]+=sign*.001*offset_mm;
                geom->pos[1]+=(i%4<2 ? 1 : -1)*.001*offset_mm;
                geom->pos[2]+=sign*.001*height_mm;
            }
            if (i!=8) throw std::runtime_error("桩数不符");
        }
        model.reset(mj_compile(spec.get(),nullptr));
        if (!model) throw std::runtime_error(mjs_getError(spec.get()));
    } else model.reset(mj_loadXML(file.c_str(),nullptr,error,sizeof(error)));
    auto* m=model.get();
    if (!m || m->nq!=23 || m->nv!=22 || m->nu!=16) throw std::runtime_error(std::string("场景错误 ")+error);
    std::unique_ptr<mjData,decltype(&mj_deleteData)> data(mj_makeData(m),mj_deleteData);
    auto* d=data.get();
    int pos[16],vel[16],feet[4];
    for (int j=0;j<16;++j) {
        int id=mj_name2id(m,mjOBJ_JOINT,names.at(j).c_str());
        if (id<=0 || m->actuator_trnid[2*j]!=id) throw std::runtime_error("电机顺序不符 "+names[j]);
        pos[j]=m->jnt_qposadr[id];
        vel[j]=m->jnt_dofadr[id];
        if (j>=12) feet[(j-12)^1]=m->jnt_bodyid[id];
    }
    std::cout<<"MuJoCo "<<mj_versionString()<<" dt="<<m->opt.timestep<<" seed="<<seed<<std::endl;
    const int course=mj_name2id(m,mjOBJ_BODY,stones ? "plum_piles" : "ditch");
    if (course<0 || (stones && m->body_geomnum[course]!=8)) throw std::runtime_error("场地不符");
    const int first=m->body_geomadr[course];
    const double ox=stones ? 2.98 : -6., oy=stones ? 1.9 : -2.;
    const double top=stones ? .20 : .36, destination=stones ? 2.90 : 1.16;
    const double duration=stones ? 20. : 8.;
    std::cout<<"task="<<rl.config_name<<" lio="<<lio<<" external="<<external<<" delay_ticks="<<delay<<" stress="<<stress<<std::endl;
    if (mismatch) std::cout<<"offset_mm="<<offset_mm<<" height_mm="<<height_mm
                           <<" base_kg="<<m->body_mass[mj_name2id(m,mjOBJ_BODY,"base")]<<std::endl;
    // 射线只查询静态场地，自身碰撞体仍参与动力学。
    Cloud cloud;
    if (lio) {
        for (int g=0;g<m->ngeom;++g) m->geom_group[g]=m->body_weldid[m->geom_bodyid[g]]!=0;
        cloud.header.frame_id="livox_frame";
        cloud.height=1;
        cloud.point_step=16;
        for (const auto* name:{"x","y","z","offset_time"}) {
            auto& f=cloud.fields.emplace_back();
            f.name=name;
            f.offset=4*(cloud.fields.size()-1);
            f.datatype=f.offset==12 ? sensor_msgs::msg::PointField::UINT32 : sensor_msgs::msg::PointField::FLOAT32;
            f.count=1;
        }
        rclcpp::sleep_for(std::chrono::seconds(1));
    }
    int passed=0;
    for (int trial=0;trial<trials;++trial) {
        mj_resetData(m,d);
        rl.episode_length_buf=0;
        rl.control.setVel(.2f,0.f,0.f);
        double dx=0.,dy=0.,yaw=0.;
        if (trials>1 || perturb) {
            auto& start=perturb ? start_rng : rng;
            dx=.02*jitter(start);
            dy=.02*jitter(start);
            yaw=3.*mjPI/180.*jitter(start);
        }
        // 压力测试只在内存中改变场地摩擦，叠加每回合固定的三维定位偏差。
        double mu=m->geom_friction[3*first], bias[3]{};
        if (stress || perturb) {
            mu=.85+.15*jitter(perturb ? start_rng : rng);
            for (int g=0;g<m->ngeom;++g)
                if (m->geom_bodyid[g]==course ||
                    (stones && std::find(feet,feet+4,m->geom_bodyid[g])!=feet+4))
                    m->geom_friction[3*g]=mu;
            if (stress) for (auto& b:bias) b=.005*jitter(rng);
        }
        d->qpos[0]=ox+(stones ? .20 : 0.)+dx;
        d->qpos[1]=oy+dy;
        d->qpos[2]=top+.35;
        d->qpos[3]=cos(yaw/2); d->qpos[6]=sin(yaw/2);
        for (int j=0;j<16;++j) d->qpos[pos[j]]=initial[j];
        mj_forward(m,d);
        nav_msgs::msg::Odometry odom;
        std::deque<std::pair<double,nav_msgs::msg::Odometry>> samples;
        double next=0.,hold=0.,max_tilt=0.,low=1.;
        int scrape=-1, covered=0, previous[6]{}, issued=0, current=-1;
        bool lifted=false, clean=true, collision=false;
        int swings=0, checked=0, missing=0, under=0, wrong_lift=0;
        double min_load=1e6;
        double sample=0.;
        double separation=1.;
        std::string reason="timeout";
        using Vec=Eigen::Vector3d;
        Vec last_vel=Vec::Zero(), previous_vel=Vec::Zero();
        // 初始化期间机身静止，在同一重置姿态下让定位端独立完成重定位。
        int tick=lio ? -800 : 0;
        auto deadline=std::chrono::steady_clock::now();
        auto last_cloud=deadline;
        int consecutive_lost=0, longest_loss=0;
        double max_cloud_gap_ms=0.;
        while (d->time < duration-1e-7) {
            if (d->time+1e-7>=next) {
                auto& state=rl.robot_state;
                std::copy_n(d->qpos+3,4,state.imu.quaternion.begin());
                std::copy_n(d->qvel+3,3,state.imu.gyroscope.begin());
                for (int j=0;j<16;++j) {
                    state.motor_state.q[j]=d->qpos[pos[j]];
                    state.motor_state.dq[j]=d->qvel[vel[j]];
                }
                if (lio) {
                    // 按绝对周期调度，避免每拍额外累加策略与积分耗时。过载时保留处理间隔，禁止突发补发。
                    if (realtime) deadline=std::max(deadline+std::chrono::milliseconds(5),
                                                    std::chrono::steady_clock::now()+std::chrono::microseconds(3500));
                    const rclcpp::Time now(10000000000LL+tick*5000000LL,RCL_ROS_TIME);
                    Clock clock;
                    // /clock 与 IMU 使用不同 DDS 队列。分段推进仿真时钟，传感器仍按整拍打戳。
                    clock.clock=now-rclcpp::Duration::from_nanoseconds(2000000);
                    clock_pub->publish(clock);
                    rclcpp::sleep_for(std::chrono::milliseconds(realtime ? 1 : 3));
                    clock.clock=now;
                    clock_pub->publish(clock);
                    rclcpp::sleep_for(std::chrono::milliseconds(realtime ? 2 : 3));
                    const Eigen::Quaterniond base(d->qpos[3],d->qpos[4],d->qpos[5],d->qpos[6]);
                    const auto R=(base*Eigen::Quaterniond(0,1,0,0)).toRotationMatrix();
                    const Vec omega=Eigen::Map<Vec>(d->qvel+3);
                    Vec world_vel=Eigen::Map<Vec>(d->qvel)+base*omega.cross(Vec(.161,-.02329,.24412));
                    // 物理步长 2 ms，控制步长 5 ms。奇数拍位于两个积分点之间。
                    if (tick>0 && tick%2) world_vel=.5*(world_vel+previous_vel);
                    const Vec accel=R.transpose()*((world_vel-last_vel)/.005+Vec(0,0,9.81));
                    last_vel=world_vel;
                    Imu imu;
                    imu.header.stamp=now;
                    imu.header.frame_id="livox_frame";
                    imu.angular_velocity.x=omega.x();
                    imu.angular_velocity.y=-omega.y();
                    imu.angular_velocity.z=-omega.z();
                    imu.linear_acceleration.x=accel.x();
                    imu.linear_acceleration.y=accel.y();
                    imu.linear_acceleration.z=accel.z();
                    if (sensor) {
                        // 仅污染雷达内置 IMU，角速度 rad/s，加速度 m/s²。
                        imu.angular_velocity.x+=.001+.002*noise(noise_rng);
                        imu.angular_velocity.y+=-.001+.002*noise(noise_rng);
                        imu.angular_velocity.z+=.001+.002*noise(noise_rng);
                        imu.linear_acceleration.x+=.02+.04*noise(noise_rng);
                        imu.linear_acceleration.y+=-.02+.04*noise(noise_rng);
                        imu.linear_acceleration.z+=.02+.04*noise(noise_rng);
                    }
                    imu_pub->publish(imu);
                    const int slot=(tick+800)%slots;
                    if (!slot) {
                        cloud.header.stamp=now;
                        cloud.data.clear();
                    }
                    constexpr int count=1000;
                    double local[3*count], world[3*count], dist[count];
                    int ids[count];
                    const Vec lidar=Eigen::Map<Vec>(d->qpos)+base*Vec(.15,0,.20);
                    const mjtByte groups[6]={1,0,0,0,0,0};
                    for (int k=0;k<count;++k) {
                        double a=mjPI*jitter(rng), e=.39+.51*jitter(rng);
                        Eigen::Map<Vec> ray(local+3*k);
                        ray=Vec(cos(e)*cos(a),cos(e)*sin(a),sin(e));
                        Eigen::Map<Vec>(world+3*k)=R*ray;
                    }
                    mj_multiRay(m,d,lidar.data(),world,groups,1,-1,ids,dist,nullptr,count,15.);
                    for (int k=0;k<count;++k) {
                        if (dist[k]<=.25 || dist[k]>=15.) continue;
                        if (sensor) dist[k]+=.001*range_mm*noise(noise_rng);
                        const Eigen::Vector3f point=(dist[k]*Eigen::Map<Vec>(local+3*k)).cast<float>();
                        // 射线按批采样，同一批共用机身位姿和时间，避免把静态回波外推到未来。
                        const uint32_t offset=slot*5000000;
                        auto n=cloud.data.size();
                        cloud.data.resize(n+16);
                        std::memcpy(cloud.data.data()+n,point.data(),12);
                        std::memcpy(cloud.data.data()+n+12,&offset,4);
                    }
                    if (slot==slots-1) {
                        cloud.row_step=cloud.data.size();
                        cloud.width=cloud.row_step/16;
                        ++frames;
                        if (sensor && .5*(1.+jitter(loss_rng))<dropout) {
                            ++lost;
                            longest_loss=std::max(longest_loss,++consecutive_lost);
                        } else {
                            const auto sent=std::chrono::steady_clock::now();
                            if (frames-lost>1) max_cloud_gap_ms=std::max(max_cloud_gap_ms,
                                std::chrono::duration<double,std::milli>(sent-last_cloud).count());
                            cloud_pub->publish(cloud);
                            last_cloud=sent;
                            consecutive_lost=0;
                        }
                    }
                    if (realtime) std::this_thread::sleep_until(deadline);
                    else rclcpp::sleep_for(std::chrono::milliseconds(7));
                    rclcpp::spin_some(node);
                    planner.Read(rl,now);
                    if (tick++<0) continue;
                } else {
                    auto& pose=odom.pose.pose;
                    pose.position.x=d->qpos[0]+bias[0];
                    pose.position.y=d->qpos[1]+bias[1];
                    pose.position.z=d->qpos[2]+bias[2];
                    pose.orientation.w=d->qpos[3]; pose.orientation.x=d->qpos[4];
                    pose.orientation.y=d->qpos[5]; pose.orientation.z=d->qpos[6];
                    auto& v=odom.twist.twist.linear;
                    v.x=d->qvel[0]; v.y=d->qvel[1]; v.z=d->qvel[2];
                    if (external) {
                        pose.position.x-=ox+(stones ? .20 : 0.);
                        pose.position.y-=oy;
                        double local[3];
                        double matrix[9];
                        mju_quat2Mat(matrix,d->qpos+3);
                        mju_mulMatTVec3(local,matrix,d->qvel);
                        v.x=local[0]; v.y=local[1]; v.z=local[2];
                        auto& w=odom.twist.twist.angular;
                        w.x=d->qvel[3]; w.y=d->qvel[4]; w.z=d->qvel[5];
                        samples.emplace_back(d->time,odom);
                        if (int(samples.size())>delay+1) samples.pop_front();
                        // 与 ROS 时间戳一致，防止 20 ms 整拍因浮点累积被误拒绝。
                        const auto age_ns=std::llround((d->time-samples.front().first)*1e9);
                        planner.UpdatePose(rl,samples.front().second,age_ns/1e9);
                    } else planner.UpdatePose(rl,odom);
                }
                if (!(stones ? rl.stones_ready : rl.gap_ready)) { reason="pose"; break; }
                const auto before=rl.episode_length_buf;
                planner.Run(rl);
                if (estimates.is_open() && rl.episode_length_buf!=before && before%4==0) {
                    const auto& pose=rl.stones_map_pose;
                    const auto* q=d->qpos+3;
                    double heading=std::atan2(2*(q[0]*q[3]+q[1]*q[2]),1-2*(q[2]*q[2]+q[3]*q[3]));
                    estimates<<d->time<<','<<d->qpos[0]-ox<<','<<d->qpos[1]-oy<<','<<d->qpos[2]<<','<<heading
                             <<','<<pose[0]<<','<<pose[1]<<','<<pose[2]<<','<<std::atan2(pose[4],pose[3])<<'\n';
                }
                next+=.005;
            }
            const auto& cmd=rl.robot_command.motor_command;
            for (int j=0;j<16;++j) {
                double effort=cmd.kp[j]*(cmd.q[j]-d->qpos[pos[j]])+cmd.kd[j]*(cmd.dq[j]-d->qvel[vel[j]])+cmd.tau[j];
                if (!std::isfinite(effort)) throw std::runtime_error("力矩异常");
                d->ctrl[j]=std::clamp(effort,-double(limits[j]),double(limits[j]));
            }
            if (lio) {
                Eigen::Quaterniond rot(d->qpos[3],d->qpos[4],d->qpos[5],d->qpos[6]);
                previous_vel=Eigen::Map<Vec>(d->qvel)+rot*Eigen::Map<Vec>(d->qvel+3).cross(Vec(.161,-.02329,.24412));
            }
            mj_step(m,d);
            // mj_step 返回的轮心、接触对与约束力均属于本次积分起点，先在同一物理时刻评分。
            const double vertical=1.-2.*(d->qpos[4]*d->qpos[4]+d->qpos[5]*d->qpos[5]);
            max_tilt=std::max(max_tilt,acos(std::clamp(vertical,-1.,1.))*180/mjPI);
            bool stable=vertical>.985 && mju_norm3(d->qvel)<.09 && mju_norm3(d->qvel+3)<.25;
            bool failed=vertical<cos(1.) || d->qpos[2]<top+.16 || d->qpos[0]-ox>destination+.15;
            // 接触对只用于评分。按几何体编号区分六个桩，不能用同一桩多次接触代替。
            int support=0, bearing=0, touching[6]{};
            double normal[4]{};
            for (int k=0;k<d->ncon;++k) {
                const auto& c=d->contact[k];
                const int a=m->geom_bodyid[c.geom[0]], b=m->geom_bodyid[c.geom[1]];
                if (a!=course && b!=course) {
                    if (a!=b && std::find(feet,feet+4,a)!=feet+4 && std::find(feet,feet+4,b)!=feet+4)
                        collision=true;
                    continue;
                }
                const int body=a==course ? b : a;
                const auto foot=std::find(feet,feet+4,body);
                if (foot==feet+4) {scrape=body; continue;}
                const int bit=1<<(foot-feet);
                const int g=c.geom[a==course ? 0 : 1];
                const double surface=stones ? d->geom_xpos[3*g+2]+m->geom_size[3*g+2] : top;
                if (std::abs(c.pos[2]-surface)>.003) continue;
                bearing|=bit;
                if (stones) {
                    double force[6];
                    mj_contactForce(m,d,k,force);
                    normal[foot-feet]+=force[0];
                }
                if (std::abs(c.pos[0]-ox-destination)<.4 && std::abs(c.pos[1]-oy)<.4)
                    support|=bit;
                if (stones && g>first && g<first+7 &&
                    std::abs(c.pos[0]-m->geom_pos[3*g]-ox)<.1 && std::abs(c.pos[1]-m->geom_pos[3*g+1]-oy)<.1)
                    touching[g-first-1]|=bit;
            }
            stable &= support==15;
            if (stones && d->time+1e-7>=sample) {
                sample+=.02;
                for (int k=0;k<6;++k) {
                    if (previous[k]&touching[k]) covered|=1<<k;
                    previous[k]=touching[k];
                }
            }
            if (stones) {
                // 每个 2 ms 物理步检查完整指令窗口，含预移重心和落地等待。接触力不回传给控制器。
                int leg=-1, raised=0, loaded=0;
                for (int i=0;i<4;++i) {
                    if (rl.stones_target[i]>.5) leg=i;
                    if (d->xpos[3*feet[i]+2]>top+.0965) raised|=1<<i;
                    if (normal[i]>0.) loaded|=1<<i;
                }
                if (leg!=current) {
                    current=leg;
                    lifted=false;
                    if (leg>=0) ++issued;
                }
                const int swing=leg>=0 ? 1<<leg : 0;
                if ((raised & swing) && !lifted) {++swings; lifted=true;}
                if (issued) {
                    if (__builtin_popcount(unsigned(loaded))<3) ++under;
                    if (raised && raised!=swing) ++wrong_lift;
                    if (leg>=0) {
                        ++checked;
                        if ((loaded | swing)!=15) ++missing;
                        for (int i=0;i<4;++i) if (i!=leg) min_load=std::min(min_load,normal[i]);
                    }
                }
                if (contacts.is_open()) {
                    contacts<<trial<<','<<d->time-m->opt.timestep<<','<<issued<<','<<leg<<','<<raised
                            <<','<<bearing<<','<<loaded;
                    for (double force:normal) contacts<<','<<force;
                    contacts<<'\n';
                }
            }
            // 轨迹和终台轮心判据使用积分终点，与 qpos 对齐。
            mj_kinematics(m,d);
            if (trace.is_open()) {
                trace<<trial<<','<<d->time;
                for (int j=0;j<23;++j) trace<<','<<d->qpos[j];
            }
            for (int i=0;i<4;++i) {
                const double* f=d->xpos+3*feet[i];
                const double x=f[0]-ox, y=f[1]-oy, z=f[2];
                low=std::min(low,z);
                stable &= std::abs(x-destination)<.36 && std::abs(y)<.36 && std::abs(z-top-.0765)<.009;
                if (i<2) separation=std::min(separation,mju_dist3(f,d->xpos+3*feet[i+2]));
                failed |= z<top+.046 || std::abs(y)>.39 || separation<.16;
                if (trace.is_open()) trace<<','<<x<<','<<y<<','<<z;
            }
            if (trace.is_open()) trace<<'\n';
            if (collision) {reason="collision";break;}
            if (scrape>=0) {reason="scrape";break;}
            if (failed) {reason="geometry";break;}
            hold=(stable && d->time>=(stones ? 14. : 6.725)) ? hold+m->opt.timestep : 0.;
        }
        clean=checked>0 && under==0 && missing==0 && wrong_lift==0;
        if (reason=="timeout" && d->time>=duration-1e-7 && hold>=.5) {
            if (stones && (covered!=63 || issued!=16 || swings!=16)) reason="coverage";
            else if (stones && !clean) reason="support";
            else {reason="pass"; ++passed;}
        }
        std::cout<<"trial="<<trial<<" "<<reason<<" t="<<d->time<<" x="<<d->qpos[0]-ox
                 <<" y="<<d->qpos[1]-oy<<" height="<<d->qpos[2]<<" min_z="<<low
                 <<" separation="<<separation<<" scrape="<<(scrape<0 ? "none" : mj_id2name(m,mjOBJ_BODY,scrape))
                 <<" tilt="<<max_tilt<<" hold="<<hold<<" mu="<<mu<<" dx="<<dx<<" dy="<<dy
                 <<" yaw="<<yaw*180/mjPI<<" bias="<<bias[0]<<","<<bias[1]<<","<<bias[2];
        if (lio) std::cout<<" realtime="<<realtime<<" cloud_hz="<<cloud_hz;
        if (sensor) std::cout<<" range_mm="<<range_mm<<" dropped="<<lost<<"/"<<frames
                            <<" longest_loss="<<longest_loss<<" max_cloud_gap_ms="<<max_cloud_gap_ms;
        if (stones) std::cout<<" coverage="<<covered<<" issued="<<issued<<" swings="<<swings<<" tripod="<<clean
                             <<" checked="<<checked<<" missing="<<missing<<" under="<<under
                             <<" wrong_lift="<<wrong_lift<<" min_support_N="<<(checked ? min_load : 0.);
        std::cout<<std::endl;
    }
    std::cout<<"通过 "<<passed<<"/"<<trials<<std::endl;
    if (lio) rclcpp::shutdown();
    return passed==trials ? 0 : 1;
}
