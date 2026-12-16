/**
 * @file gimbal_control.h
 * @brief 云台控制接口 (DR16 遥控器)
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "dj_motor_ctrl.h"
#include "pid_device.h"

/**
 * @brief 云台 3D 仿真遥测快照（位于 DTCMRAM，供 EmberProbe SWD 实时采样）。
 */
typedef struct {
  uint32_t seq;               /**< 周期递增帧号 */
  uint32_t tick_ms;           /**< HAL_GetTick() 采样时间戳 (ms) */
  float yaw_deg;              /**< YAW 当前陀螺仪角度 (°) */
  float pitch_deg;            /**< PITCH 当前陀螺仪角度 (°) */
  float yaw_target_deg;       /**< YAW 目标陀螺仪角度 (°) */
  float pitch_target_deg;     /**< PITCH 目标陀螺仪角度 (°) */
  uint16_t yaw_encoder_raw;   /**< YAW 原始编码器值 0..8191（仅遥测观察） */
  uint16_t pitch_encoder_raw; /**< PITCH 原始编码器值 0..8191（仅遥测观察） */
  uint8_t online_mask;        /**< bit0=YAW 电机在线，bit1=PITCH 电机在线，bit2=IMU 在线 */
  uint8_t mode;               /**< 0=离线/停止，1=YAW锁当前航向+PITCH手动，2=YAW自由+PITCH手动 */
} gimbal_sim_telemetry_t;

/** 全局云台 3D 仿真遥测实例。 */
extern gimbal_sim_telemetry_t g_gimbal_sim_telemetry;

/** 注册云台电机（CAN2 YAW ID1 + CAN2 PITCH ID2；须在 CAN Start 之前调用）。 */
err_t gimbal_control_init(void);

/**
 * @brief 初始化云台电机速度环与位置环 PID 参数
 */
void gimbal_speed_pid_init(void);

/** 公共 PID 设备：0=YAW，1=PITCH；越界返回 NULL。
 *  控制前须完成 gimbal_control_init 和 gimbal_speed_pid_init。 */
pid_device_t* gimbal_get_pid_device(uint8_t motor_index);

/** 获取云台 GM6020 实例：0=YAW，1=PITCH；越界返回 NULL。 */
dj_motor_t* gimbal_get_motor(uint8_t motor_index);

/** 获取云台 3D 仿真遥测只读快照。 */
const gimbal_sim_telemetry_t* gimbal_get_sim_telemetry(void);

/**
 * @brief 获取云台相对底盘正前方的偏角（俯视逆时针为正，范围 [-180, 180)°）
 * @param out_rel_deg 输出相对偏角 (°)
 * @return true 有效（YAW 电机在线且反馈有效），false 无效
 */
bool gimbal_get_yaw_relative_deg(float* out_rel_deg);

/**
 * @brief 云台模式控制主函数
 * @details 根据遥控器状态执行对应的云台控制逻辑
 */
void Gimbal_Mode(void);
