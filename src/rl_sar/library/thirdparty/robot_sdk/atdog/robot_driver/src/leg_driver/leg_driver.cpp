#include "leg_driver/leg_driver.hpp"

#include <algorithm>
#include <array>
#include <cstring>
#include <iostream>


// constexpr uint16_t kLegDriverVendorId = 0x0483;
// constexpr uint16_t kLegDriverProductId = 0x5740;


LegDriver::LegDriver(uint16_t vid, uint16_t pid) {
    cdc_trans = std::make_unique<CDCTrans>();
    cdc_trans->regeiser_recv_cb([this](const uint8_t* data, int size) {
        if (data == nullptr || size < static_cast<int>(sizeof(int))) {
            return;
        }

        std::lock_guard<std::mutex> lock(state_mutex_);

        int pack_type = -1;
        std::memcpy(&pack_type, data, sizeof(pack_type));

        const bool is_pack3 = pack_type == 3 && size == static_cast<int>(sizeof(DogStatePack3_t));
        const bool is_pack0 = pack_type == 0 && size == static_cast<int>(sizeof(DogStatePack0_t));

        if ((!is_pack3) && (!is_pack0))
            return;

        LegState_t* legs_state;

        if (is_pack3) {
            legs_state = state_pack.pack3.leg;
            std::memcpy(&state_pack.pack3, data, size);
            this->last_time = state_pack.pack3.timestamp;
        }
        else if (is_pack0) {
            legs_state = state_pack.pack0.leg;
            std::memcpy(&state_pack.pack0, data, size);
            // TODO:复制IMU信息
            imu         = state_pack.pack0.imu;
            imu_updated = true;

            this->last_time = state_pack.pack0.timestamp;
        }

        const bool need_reset_filter = first_update;

        for (int i = 0; i < 4; ++i) {
            for (int j = 0; j < 3; ++j) {
                position[i][j]       = legs_state[i].joint[j].rad;
                filtered_omega[i][j] = legs_state[i].joint[j].omega;

                if (need_reset_filter) {
                    torque_filters[i][j].reset(legs_state[i].joint[j].torque);
                    filtered_torque[i][j] = legs_state[i].joint[j].torque;
                } else {
                    filtered_torque[i][j] = torque_filters[i][j].update(legs_state[i].joint[j].torque);
                }
            }

            filtered_wheel_rad[i] = legs_state[i].wheel.rad;
            filtered_wheel_omega[i] = legs_state[i].wheel.omega;
            if (need_reset_filter) {
                wheel_torque_filters[i].reset(legs_state[i].wheel.torque);
                filtered_wheel_torque[i] = legs_state[i].wheel.torque;
            } else {
                filtered_wheel_torque[i] = wheel_torque_filters[i].update(legs_state[i].wheel.torque);
            }
        }

        motor_has_error = false;
        uint16_t motor_error_code = 0;

        if (is_pack3&&state_pack.pack3.watch_dog) {
            motor_has_error = true;
            motor_error_code = state_pack.pack3.watch_dog;
            std::cout << "下位机掉线:" << state_pack.pack3.watch_dog << std::endl;
        }
        else if(is_pack0&&state_pack.pack0.watch_dog)
        {
            motor_has_error = true;
            motor_error_code = state_pack.pack0.watch_dog;
            std::cout << "下位机掉线:" << state_pack.pack0.watch_dog << std::endl;
        }

        auto motor_error_callback = motor_error_callback_;



        first_update = false;

        if (motor_has_error && motor_error_callback) {
            motor_error_callback(motor_error_code);
        }

        // std::cout<<"joint1_pos="<<position[0][0]<<std::endl;
    });

    if (!cdc_trans->open(vid, pid)) {
        exit_thread = true;
        std::cerr << "[LegDriver] Failed to open USB CDC device " << std::hex << vid << ":" << pid << std::dec << std::endl;
        return;
    }

    usb_event_handle_thread = std::make_unique<std::thread>([this]() {
        while (!exit_thread) {
            cdc_trans->process_once();
        }
    });
}

bool LegDriver::get_imu_state(std::array<float,4> &q,std::array<float,3> &w) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (!imu_updated)
        return false;
    q[0]=imu.w;
    q[1]=imu.x;
    q[2]=imu.y;
    q[3]=imu.z;

    w[0]=imu.wx;
    w[1]=imu.wy;
    w[2]=imu.wz;
    return true;
}

void LegDriver::set_motor_error_callback(std::function<void(uint16_t)> callback) {
    std::lock_guard<std::mutex> lock(state_mutex_);
    motor_error_callback_ = std::move(callback);
}

LegDriver::~LegDriver() {
    exit_thread = true;

    if (usb_event_handle_thread && usb_event_handle_thread->joinable()) {
        usb_event_handle_thread->join();
    }

    if (cdc_trans) {
        cdc_trans->close();
    }
}

bool LegDriver::get_leg_state(std::array<LegState_t, 4>& legs_state, uint32_t& last_time) {
    // 帧时间戳和关节数据必须来自同一次接收。
    std::lock_guard<std::mutex> lock(state_mutex_);
    last_time = this->last_time;
    if (first_update)      // 完成首次更新后再去给电机提供数值
        return false;

    if (motor_has_error)
        return false;

    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 3; ++j) {
            legs_state[i].joint[j].rad    = position[i][j];
            legs_state[i].joint[j].omega  = filtered_omega[i][j];
            legs_state[i].joint[j].torque = filtered_torque[i][j];
        }
        legs_state[i].wheel.rad    = filtered_wheel_rad[i];
        legs_state[i].wheel.omega  = filtered_wheel_omega[i];
        legs_state[i].wheel.torque = filtered_wheel_torque[i];
    }
    return true;
}

bool LegDriver::set_leg_target(const std::array<LegTarget_t, 4>& legs_target, uint32_t time) {
    if (!cdc_trans) {
        return false;
    }

    DogTargetPack_t target_pack{};
    target_pack.pack_type = 4;

    if (enable_control_) { // 正常模式
        for (int i = 0; i < 4; i++)
            target_pack.leg[i] = legs_target[i];
        target_pack.timestamp = time;
    } else {               // 安全阻尼模式
        for (int i = 0; i < 4; i++) {
            for (int j = 0; j < 3; j++) {
                target_pack.leg[i].joint[j].rad    = 0.0f;
                target_pack.leg[i].joint[j].omega  = 0.0f;
                target_pack.leg[i].joint[j].torque = 0.0f;
                target_pack.leg[i].joint[j].kp     = 0.0f;
                target_pack.leg[i].joint[j].kd     = joint_default_kd;
            }
            target_pack.leg[i].wheel.omega  = 0.0f;
            target_pack.leg[i].wheel.kd = 0.0f;
        }
    }
    return cdc_trans->send_struct(target_pack);
}

bool LegDriver::get_leg_state(std::array<LegState_t, 4>& legs_state) {
    uint32_t stamp;
    return get_leg_state(legs_state, stamp);
}

bool LegDriver::enable_control(bool cmd) {
    enable_control_ = cmd;
    first_update    = true;
    return enable_control_;
}
