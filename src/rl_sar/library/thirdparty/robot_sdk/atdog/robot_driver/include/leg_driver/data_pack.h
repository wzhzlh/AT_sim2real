#ifndef __DATAPACK_H__
#define __DATAPACK_H__

#include <cstdint>

#pragma pack(1)

typedef struct {
    float rad;
    float omega;
    float torque;
    float kp;
    float kd;
} MotorTarget_t;

typedef struct {
    float rad;                 // 目标轮子角度 (rad)，停车保持用
    float omega;               // 目标轮子角速度 (rad/s)
    float torque;              // 前馈力矩 (N·m)
    float kp;                  // 位置增益
    float kd;                  // 电机侧速度增益（下位机 run.h: WheelTarget_t.kd）
} WheelTarget_t;

typedef struct {
    MotorTarget_t joint[3];
    WheelTarget_t wheel;
} LegTarget_t;


typedef struct {
    struct {
        float x, y, z;
    }angular_vel;
    struct {
        float x, y, z;
    }acc;
    struct {
        float  roll,pitch,yaw;
    }angle;
} JY61_Typedef;

typedef struct{
    float wx;
    float wy;
    float wz;

    float w;
    float x;
    float y;
    float z;
}IMU_t;

typedef struct {
    float rad;
    float omega;
    float torque;
} MotorState_t;

typedef struct {
    float rad;                 // 相对上电位置的轮子角度 (rad)
    float omega;
    float torque;
} WheelState_t;

typedef struct {
    MotorState_t joint[3];
    WheelState_t wheel;
} LegState_t;

typedef struct {
    float vx;
    float vy;
    float omega;
    float wheel_v;
} Remotepack_t;

// 包类型为0——全功能包
// 下位机 run.h MotorStatePack_t：4 + 4*48 + 48 + 2 + 4 = 250 bytes
typedef struct {
    int pack_type;
    LegState_t leg[4];
    WheelState_t wheel[4];     // 下位机额外上报的轮子状态副本
    uint16_t watch_dog;        // 掉线电机位标志
    uint32_t timestamp;
} DogStatePack3_t;

// 保留旧 pack0 定义以兼容其它固件；下位机 run.h 当前不发送该包。
typedef struct {
    int pack_type;
    LegState_t leg[4];
    IMU_t imu;
    uint16_t watch_dog;
    uint32_t timestamp;
} DogStatePack0_t;

// 下位机 run.h MotorTargetPack_t：4 + 4*(3*20+20) + 4 = 328 bytes
typedef struct {
    int pack_type;
    LegTarget_t leg[4];
    uint32_t timestamp;
} DogTargetPack_t;



#pragma pack()

#endif