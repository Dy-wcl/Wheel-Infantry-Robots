/**
 * @file gimbal_control.c
 * @brief 云台控制实现（DR16 遥控器，纯陀螺仪欧拉角 + 角速度串级闭环）
 *
 * @note 本文件参考 steer 工程纯陀螺仪云台实现，并适配本工程硬件抽象接口：
 *       1. FDCAN1 / FDCAN3 共享 DJI 总线 getter -> 本工程 CAN2 + dj_motor_bus_init；
 *       2. LOG_DEBUG/INFO/WARN/ERROR(标签, ...) -> LOG* 宏（无标签）；
 *       3. 电机 ID：YAW = CAN2 ID1，PITCH = CAN2 ID2
 */
#include "gimbal_control.h"
#include "bsp_log.h"

#include <math.h>
#include <stdbool.h>
#include <string.h>

#include "FreeRTOS.h"
#include "bsp_can.h"
#include "can.h"
#include "comp_utils.h"
#include "dj_motor_ctrl.h"
#include "dr16.h"
#include "imu_485_task.h"
#include "pid_location.h"
#include "task.h"
#include "vision_task.h"

/* 本工程日志宏不带模块标签，这里把下载代码的 LOG_*(标签, fmt, ...) 适配过来。 */
#ifndef LOG_DEBUG
#define LOG_DEBUG(tag, format, ...) LOGCALUATE(format, ##__VA_ARGS__)
#endif
#ifndef LOG_INFO
#define LOG_INFO(tag, format, ...) LOGINFO(format, ##__VA_ARGS__)
#endif
#ifndef LOG_WARN
#define LOG_WARN(tag, format, ...) LOGWARNING(format, ##__VA_ARGS__)
#endif
#ifndef LOG_ERROR
#define LOG_ERROR(tag, format, ...) LOGERROR(format, ##__VA_ARGS__)
#endif

/* DR16 task owns the decoded command and updates it periodically. */
extern DR16_t* dr16;

typedef enum {
  GIMBAL_AXIS_YAW = 0U,
  GIMBAL_AXIS_PITCH = 1U,
  GIMBAL_AXIS_COUNT = 2U,
} gimbal_axis_e;

typedef enum {
  GIMBAL_MODE_OFFLINE = 0U,
  GIMBAL_MODE_LOCK_YAW = 1U,
  GIMBAL_MODE_FREE = 2U,
  GIMBAL_MODE_STOP = 3U,
  GIMBAL_MODE_AUTO_AIM = 4U,
} gimbal_mode_e;

/* 云台控制与软限位参数（控制周期 2 ms = 500 Hz） */
#define GIMBAL_CTRL_FREQ_HZ (500.0f)
#define GIMBAL_RC_DEADZONE (0.05f)
#define GIMBAL_YAW_SENSITIVITY_DEG (0.36f)   /* YAW 每周期最大角度增量 (°)，约 180 °/s */
#define GIMBAL_PITCH_SENSITIVITY_DEG (0.22f) /* PITCH 每周期最大角度增量 (°)，约 110 °/s */
#define GIMBAL_MOTOR_OFFLINE_TIMEOUT_MS (50U)
#define GIMBAL_RAD_TO_DEG (57.295779513f)
/* 云台朝向底盘正前方 (+X) 时的 YAW 电机原始编码器标定值 (0..8191) */
#define GIMBAL_YAW_FRONT_ENC (5455U)

/* PITCH 陀螺仪绝对软限位（°）：实测最高仰角 -32.0°、最低俯角 +22.0° */
#define GIMBAL_IMU_PITCH_MIN_DEG (-32.0f)
#define GIMBAL_IMU_PITCH_MAX_DEG (22.0f)
#define GIMBAL_PITCH_SOFT_ZONE_DEG (5.0f) /* 限位软缓冲减速区宽度 (°)，消除到限位急刹卡顿 */

/* 便于 EmberProbe 波形图与调参直接观察的单轴实时状态 */
typedef struct {
  float target_angle_deg; /* 目标角度 (°) */
  float actual_angle_deg; /* 实际角度 (°) */
  float angle_error_deg;  /* 角度误差 (°) */
  float target_speed_dps; /* 目标角速度 (deg/s) */
  float actual_speed_dps; /* 实际角速度 (deg/s) */
  float speed_error_dps;  /* 角速度误差 (deg/s) */
  float output_voltage;   /* PID 输出电压指令 */
  int16_t motor_command;  /* 限幅后实际下发给 GM6020 的指令 */
} gimbal_axis_debug_t;

/* 速度环（IMU 角速度 deg/s -> GM6020 电压）与位置环（IMU 欧拉角 ° -> 目标 deg/s） */
__attribute__((used)) PIDInstance gimbal_yaw_speed_pid;
__attribute__((used)) PIDInstance gimbal_yaw_location_pid;
__attribute__((used)) PIDInstance gimbal_pitch_speed_pid;
__attribute__((used)) PIDInstance gimbal_pitch_location_pid;
__attribute__((used)) gimbal_axis_debug_t gimbal_yaw_debug;
__attribute__((used)) gimbal_axis_debug_t gimbal_pitch_debug;
__attribute__((used)) gimbal_sim_telemetry_t g_gimbal_sim_telemetry;

/**
 * @brief 云台单轴硬件映射、极性与调参对象表
 * - YAW   = CAN2 1 号 GM6020（反馈 0x205，控制组 0x1FF 槽 0）
 * - PITCH = CAN2 2 号 GM6020（反馈 0x206，控制组 0x1FF 槽 1）
 *
 * 两台电机同总线、同控制组，必须注册在同一个 dj_motor_bus_t 上，
 * 否则两块各自发出的 0x1FF 帧会互相把对方槽位清 0。
 */
typedef struct {
  uint8_t can_id;             /**< GM6020 电机 ID */
  uint8_t gyro_axis;          /**< DM-IMU-L1 角速度轴索引（X=0, Y=1, Z=2） */
  float imu_sign;             /**< 陀螺仪角度/角速度反馈极性（+1 / -1） */
  float rc_sign;              /**< 遥控摇杆映射方向（+1 / -1） */
  float motor_sign;           /**< 电机输出电压极性（保证闭环负反馈） */
  float sensitivity_deg;      /**< 每周期最大角度增量 (°) */
  bool wrap_360;              /**< 是否按 ±180° 环形最短路径闭环 */
  PIDInstance* speed_pid;     /**< 速度内环 PID */
  PIDInstance* location_pid;  /**< 位置外环 PID */
  gimbal_axis_debug_t* debug; /**< EmberProbe 调试观测结构体 */
  const char* name;           /**< 轴名称（日志打印用） */
} gimbal_axis_cfg_t;

static const gimbal_axis_cfg_t gimbal_axis_cfg[GIMBAL_AXIS_COUNT] = {
    [GIMBAL_AXIS_YAW] =
        {
            .can_id = 1U,
            .gyro_axis = 2U,
            .imu_sign = 1.0f,
            .rc_sign = -1.0f,
            .motor_sign = 1.0f,
            .sensitivity_deg = GIMBAL_YAW_SENSITIVITY_DEG,
            .wrap_360 = true,
            .speed_pid = &gimbal_yaw_speed_pid,
            .location_pid = &gimbal_yaw_location_pid,
            .debug = &gimbal_yaw_debug,
            .name = "CAN2 YAW",
        },
    [GIMBAL_AXIS_PITCH] =
        {
            .can_id = 2U,
            .gyro_axis = 1U,
            .imu_sign = 1.0f,
            .rc_sign = 1.0f,
            .motor_sign = -1.0f,
            .sensitivity_deg = GIMBAL_PITCH_SENSITIVITY_DEG,
            .wrap_360 = false,
            .speed_pid = &gimbal_pitch_speed_pid,
            .location_pid = &gimbal_pitch_location_pid,
            .debug = &gimbal_pitch_debug,
            .name = "CAN2 PITCH",
        },
};

/* 云台电机、PID 设备与闭环运行状态 */
static dj_motor_bus_t gimbal_bus; /* CAN2 上的云台总线（YAW 与 PITCH 共用） */
static dj_motor_t gimbal_motors[GIMBAL_AXIS_COUNT];
static pid_device_t gimbal_pid_devices[GIMBAL_AXIS_COUNT];
static float gimbal_target_deg[GIMBAL_AXIS_COUNT];
static bool gimbal_target_ready[GIMBAL_AXIS_COUNT];
static bool gimbal_stop_pid_reset_done;
static bool gimbal_imu_missing_logged;
static uint8_t gimbal_motor_offline_mask;

typedef struct {
  bool ready;
  float angle_deg[GIMBAL_AXIS_COUNT];
  float speed_dps[GIMBAL_AXIS_COUNT];
} gimbal_imu_state_t;

/** 将任意角度归一化到 [-180, 180)°。 */
static float gimbal_wrap_deg_180(float deg) {
  float wrapped = fmodf(deg + 180.0f, 360.0f);
  if (wrapped < 0.0f) {
    wrapped += 360.0f;
  }
  return wrapped - 180.0f;
}

/** 遥控器摇杆死区处理。 */
static float gimbal_apply_deadzone(float input) {
  return (fabsf(input) < GIMBAL_RC_DEADZONE) ? 0.0f : input;
}

/** 复位云台单轴 PID 实例。 */
static void gimbal_reset_axis_pids(uint8_t axis) {
  if (axis < GIMBAL_AXIS_COUNT) {
    PIDReset(gimbal_axis_cfg[axis].speed_pid);
    PIDReset(gimbal_axis_cfg[axis].location_pid);
  }
}

/** 复位云台全部速度环与位置环 PID。 */
static void gimbal_reset_all_pids(void) {
  for (uint8_t i = 0U; i < GIMBAL_AXIS_COUNT; ++i) {
    gimbal_reset_axis_pids(i);
  }
}

/** 检查电机指令写入结果；瞬态 CAN 拥塞允许下周期重试。 */
static void gimbal_check_cmd_err(uint8_t axis, const char* op, err_t err) {
  if ((err != OK) && (err != BUSY) && (err != FAILED)) {
    LOG_ERROR("云台计算", "%s %s失败 err=%d", gimbal_axis_cfg[axis].name, op,
              (int)err);
    VERIFY(err == OK);
  }
}

/** 在临界区内原子读取 DM-IMU-L1 欧拉角与角速度快照。 */
static void gimbal_read_imu_state(gimbal_imu_state_t* out) {
  memset(out, 0, sizeof(*out));
  if (imu_485_device == NULL) {
    return;
  }

  bool online = false;
  uint16_t valid = 0U;
  dm_imu_t_t snap;

  taskENTER_CRITICAL();
  online = imu_485_device->online_;
  valid = imu_485_device->meta.valid;
  snap = imu_485_device->data;
  taskEXIT_CRITICAL();

  const uint16_t required = (uint16_t)(IMU485_VALID_EULER | IMU485_VALID_GYRO);
  if (!online || ((valid & required) != required)) {
    return;
  }

  const float raw_angle[GIMBAL_AXIS_COUNT] = {snap.yaw, snap.pitch};
  for (uint8_t i = 0U; i < GIMBAL_AXIS_COUNT; ++i) {
    const gimbal_axis_cfg_t* cfg = &gimbal_axis_cfg[i];
    const float raw_gyro = snap.gyro[cfg->gyro_axis];
    if (!isfinite(raw_angle[i]) || !isfinite(raw_gyro)) {
      return;
    }
    const float angle = raw_angle[i] * cfg->imu_sign;
    out->angle_deg[i] = cfg->wrap_360 ? gimbal_wrap_deg_180(angle) : angle;
    out->speed_dps[i] = raw_gyro * GIMBAL_RAD_TO_DEG * cfg->imu_sign;
  }
  out->ready = true;
}

/** 将浮点控制量按电机限幅并写入对应 DJI 电机。 */
static err_t gimbal_write_motor_output(uint8_t axis, float output) {
  dj_motor_t* motor = &gimbal_motors[axis];
  const float limit = (float)dj_motor_drv_command_limit(motor->type);
  if (!isfinite(output) || (limit <= 0.0f)) {
    return ARG_ERR;
  }
  float cmd = output;
  clampf(&cmd, -limit, limit);
  return dj_motor_set_command(motor, (int16_t)cmd);
}

/** 停机或离线时刷新单轴调试观测量（保留 IMU 实测值，控制量清零）。 */
static void gimbal_clear_axis_debug(uint8_t axis,
                                    const gimbal_imu_state_t* imu) {
  gimbal_axis_debug_t* dbg = gimbal_axis_cfg[axis].debug;
  const bool imu_ok = (imu != NULL) && imu->ready;
  dbg->actual_angle_deg = imu_ok ? imu->angle_deg[axis] : 0.0f;
  dbg->actual_speed_dps = imu_ok ? imu->speed_dps[axis] : 0.0f;
  dbg->target_speed_dps = 0.0f;
  dbg->angle_error_deg = 0.0f;
  dbg->speed_error_dps = 0.0f;
  dbg->output_voltage = 0.0f;
  dbg->motor_command = 0;
}

/** PITCH 软限位缓冲：接近限位时对继续压向限位的增量线性减速，离开限位保持全速。 */
static float gimbal_apply_pitch_soft_limit(float target_deg, float delta_deg) {
  if (delta_deg > 0.0f) {
    const float dist = GIMBAL_IMU_PITCH_MAX_DEG - target_deg;
    if (dist <= 0.0f) {
      return 0.0f;
    }
    if (dist < GIMBAL_PITCH_SOFT_ZONE_DEG) {
      return delta_deg * (dist / GIMBAL_PITCH_SOFT_ZONE_DEG);
    }
  } else if (delta_deg < 0.0f) {
    const float dist = target_deg - GIMBAL_IMU_PITCH_MIN_DEG;
    if (dist <= 0.0f) {
      return 0.0f;
    }
    if (dist < GIMBAL_PITCH_SOFT_ZONE_DEG) {
      return delta_deg * (dist / GIMBAL_PITCH_SOFT_ZONE_DEG);
    }
  }
  return delta_deg;
}

static void gimbal_speed_pid_init_single(PIDInstance* pid, float kp, float ki,
                                         float kd, float max_out,
                                         float integral_limit) {
  ASSERT(pid != NULL);
  PIDInit(pid, kp, ki, kd, max_out, integral_limit, 0.0f,
          PID_Integral_Limit | PID_Derivative_On_Measurement |
              PID_OutputFilter | PID_DerivativeFilter,
          0.0f, 0.0f, 0.0005f, 0.0005f);
}

/** 位置外环传入 (error_deg, 0)，禁止开启 PID_Derivative_On_Measurement。 */
static void gimbal_location_pid_init_single(PIDInstance* pid, float kp,
                                            float ki, float kd, float max_out) {
  ASSERT(pid != NULL);
  PIDInit(pid, kp, ki, kd, max_out, 50.0f, 0.0f,
          PID_Integral_Limit | PID_OutputFilter | PID_DerivativeFilter, 0.0f,
          0.0f, 0.0005f, 0.0005f);
}

/**
 * @brief 注册云台两台 GM6020 电机（CAN2 YAW ID1 + CAN2 PITCH ID2）
 * @return OK 或错误码
 */
err_t gimbal_control_init(void) {
  LOG_DEBUG("云台计算", "开始注册 CAN2 YAW (ID1) 与 CAN2 PITCH (ID2) 电机");
  memset(&g_gimbal_sim_telemetry, 0, sizeof(g_gimbal_sim_telemetry));

  /* 获取 CAN2 的 BSP 对象（底盘与云台共用 CAN2：底盘占 0x200 组，云台占 0x1FF 组） */
  ASSERT(CAN2 != NULL);
  const BSP_CAN_t can_id = BSP_CAN_get_id(CAN2);
  ASSERT(can_id != BSP_CAN_ID_ERROR);
  if (can_id == BSP_CAN_ID_ERROR) {
    LOG_ERROR("云台计算", "CAN2 BSP 对象查找失败");
    return NOT_FOUND;
  }

  STM32CAN_t* can2 = STM32CAN_GetInstance(can_id);
  ASSERT(can2 != NULL);
  if (can2 == NULL) {
    LOG_ERROR("云台计算", "CAN2 实例获取失败");
    return PTR_NULL;
  }

  const err_t bus_err = dj_motor_bus_init(&gimbal_bus, can2);
  if (bus_err != OK) {
    LOG_ERROR("云台计算", "云台总线初始化失败 err=%d", (int)bus_err);
    VERIFY(bus_err == OK);
    return bus_err;
  }

  for (uint8_t i = 0U; i < GIMBAL_AXIS_COUNT; ++i) {
    const gimbal_axis_cfg_t* cfg = &gimbal_axis_cfg[i];
    const err_t err = dj_motor_init(&gimbal_motors[i], &gimbal_bus,
                                    DJ_MOTOR_GM6020, cfg->can_id, false);
    if (err != OK) {
      LOG_ERROR("云台计算", "%s 电机注册失败 motor=%u err=%d", cfg->name,
                (unsigned)cfg->can_id, (int)err);
      VERIFY(err == OK);
      return err;
    }
  }

  LOG_DEBUG("云台计算", "云台 YAW (CAN2 ID1) 与 PITCH (CAN2 ID2) 注册完成");
  return OK;
}

void gimbal_speed_pid_init(void) {
  /* YAW 纯陀螺仪双环：高内/外环 Kp 提升跟手度，保留 Ki 消除静止摩擦静差 */
  gimbal_speed_pid_init_single(&gimbal_yaw_speed_pid, 40.0f, 3.0f, 0.0f,
                               25000.0f, 6000.0f);
  gimbal_location_pid_init_single(&gimbal_yaw_location_pid, 16.0f, 0.0f, 0.0f,
                                  360.0f);

  /* PITCH 纯陀螺仪双环：高内环 Kp/Ki 加快响应并补平高仰角处的重力/线束静差 */
  gimbal_speed_pid_init_single(&gimbal_pitch_speed_pid, 80.0f, 25.0f, 0.0f,
                               25000.0f, 12000.0f);
  gimbal_location_pid_init_single(&gimbal_pitch_location_pid, 20.0f, 0.0f, 0.0f,
                                  360.0f);

  for (uint8_t i = 0U; i < GIMBAL_AXIS_COUNT; ++i) {
    const gimbal_axis_cfg_t* cfg = &gimbal_axis_cfg[i];
    VERIFY(pid_device_init(&gimbal_pid_devices[i], &gimbal_motors[i],
                           PID_DEVICE_POSITIONAL, cfg->speed_pid,
                           cfg->location_pid) == OK);
    memset(cfg->debug, 0, sizeof(*cfg->debug));
    gimbal_target_deg[i] = 0.0f;
    gimbal_target_ready[i] = false;
  }

  gimbal_stop_pid_reset_done = false;
  gimbal_imu_missing_logged = false;
  gimbal_motor_offline_mask = 0U;
  LOG_DEBUG("云台计算", "云台纯陀螺仪串级 PID 初始化完成");
}

pid_device_t* gimbal_get_pid_device(uint8_t motor_index) {
  return motor_index < GIMBAL_AXIS_COUNT ? &gimbal_pid_devices[motor_index]
                                         : NULL;
}

dj_motor_t* gimbal_get_motor(uint8_t motor_index) {
  return motor_index < GIMBAL_AXIS_COUNT ? &gimbal_motors[motor_index] : NULL;
}

const gimbal_sim_telemetry_t* gimbal_get_sim_telemetry(void) {
  return &g_gimbal_sim_telemetry;
}

bool gimbal_get_yaw_relative_deg(float* out_rel_deg) {
  if ((out_rel_deg == NULL) || !gimbal_motors[GIMBAL_AXIS_YAW].initialized) {
    return false;
  }

  const uint32_t now_tick = HAL_GetTick();
  dj_motor_feedback_t fb;
  if (!dj_motor_is_online(&gimbal_motors[GIMBAL_AXIS_YAW], now_tick,
                          GIMBAL_MOTOR_OFFLINE_TIMEOUT_MS) ||
      (dj_motor_get_feedback(&gimbal_motors[GIMBAL_AXIS_YAW], &fb) != OK) ||
      !fb.valid || !isfinite(fb.position_deg)) {
    return false;
  }

  const float front_deg = dj_motor_drv_encoder_to_deg(GIMBAL_YAW_FRONT_ENC);
  /* >0 表示云台偏在底盘左侧（俯视逆时针），<0 表示偏在右侧（顺时针） */
  *out_rel_deg = circle_error(fb.position_deg, front_deg, 360.0f);
  return true;
}

static void gimbal_update_sim_telemetry(uint8_t mode,
                                        const gimbal_imu_state_t* imu) {
  const uint32_t now_tick = HAL_GetTick();
  gimbal_sim_telemetry_t snap = g_gimbal_sim_telemetry;

  snap.seq += 1U;
  snap.tick_ms = now_tick;
  snap.yaw_target_deg = gimbal_target_deg[GIMBAL_AXIS_YAW];
  snap.pitch_target_deg = gimbal_target_deg[GIMBAL_AXIS_PITCH];
  snap.online_mask = 0U;
  snap.mode = mode;

  if ((imu != NULL) && imu->ready) {
    snap.yaw_deg = imu->angle_deg[GIMBAL_AXIS_YAW];
    snap.pitch_deg = imu->angle_deg[GIMBAL_AXIS_PITCH];
    snap.online_mask |= (uint8_t)(1U << 2U);
  }

  for (uint8_t i = 0U; i < GIMBAL_AXIS_COUNT; ++i) {
    dj_motor_feedback_t fb;
    if (gimbal_motors[i].initialized &&
        (dj_motor_get_feedback(&gimbal_motors[i], &fb) == OK) && fb.valid) {
      if (i == GIMBAL_AXIS_YAW) {
        snap.yaw_encoder_raw = fb.encoder_raw;
      } else {
        snap.pitch_encoder_raw = fb.encoder_raw;
      }
      if (dj_motor_is_online(&gimbal_motors[i], now_tick,
                             GIMBAL_MOTOR_OFFLINE_TIMEOUT_MS)) {
        snap.online_mask |= (uint8_t)(1U << i);
      }
    }
  }

  g_gimbal_sim_telemetry = snap;
}

/** 安全停止云台双电机；保持每周期写入零指令，保证 0x1FF 组内两台电机同帧拼包发送。 */
static void gimbal_stop(void) {
  if (!gimbal_stop_pid_reset_done) {
    gimbal_reset_all_pids();
    gimbal_stop_pid_reset_done = true;
  }

  gimbal_imu_state_t imu;
  gimbal_read_imu_state(&imu);

  for (uint8_t i = 0U; i < GIMBAL_AXIS_COUNT; ++i) {
    gimbal_target_ready[i] = false;
    if (gimbal_motors[i].initialized) {
      gimbal_check_cmd_err(i, "零指令写入",
                           dj_motor_set_command(&gimbal_motors[i], 0));
    }
    gimbal_clear_axis_debug(i, &imu);
  }

  gimbal_update_sim_telemetry(0U, &imu);
}

/** 执行单轴纯陀螺仪串级闭环（支持遥控手瞄或视觉自瞄绝对角+速度前馈，含离线保护与软限位）。 */
static void gimbal_apply_axis_imu(uint8_t axis, float rc_input,
                                  bool lock_target, bool use_vision_target,
                                  float vision_target_deg, float vision_ff_dps,
                                  const gimbal_imu_state_t* imu,
                                  uint32_t now_tick) {
  if (!gimbal_motors[axis].initialized) {
    return;
  }

  const gimbal_axis_cfg_t* cfg = &gimbal_axis_cfg[axis];
  const uint8_t bit = (uint8_t)(1U << axis);

  if (!dj_motor_is_online(&gimbal_motors[axis], now_tick,
                          GIMBAL_MOTOR_OFFLINE_TIMEOUT_MS)) {
    gimbal_target_ready[axis] = false;
    if ((gimbal_motor_offline_mask & bit) == 0U) {
      gimbal_motor_offline_mask |= bit;
      LOG_WARN("云台计算", "%s 离线或无反馈 motor=%u fb=0x%03X，该轴保持零输出",
               cfg->name, (unsigned)gimbal_motors[axis].device_id,
               (unsigned)gimbal_motors[axis].route.feedback_id);
    }
    gimbal_reset_axis_pids(axis);
    gimbal_check_cmd_err(axis, "离线占位零指令写入",
                         dj_motor_set_command(&gimbal_motors[axis], 0));
    gimbal_clear_axis_debug(axis, imu);
    return;
  }

  if ((gimbal_motor_offline_mask & bit) != 0U) {
    gimbal_motor_offline_mask &= (uint8_t)~bit;
    LOG_INFO("云台计算", "%s 反馈已恢复 motor=%u fb=0x%03X", cfg->name,
             (unsigned)gimbal_motors[axis].device_id,
             (unsigned)gimbal_motors[axis].route.feedback_id);
  }

  const float actual_deg = imu->angle_deg[axis];
  const float actual_dps = imu->speed_dps[axis];

  if (!gimbal_target_ready[axis]) {
    gimbal_target_deg[axis] = actual_deg;
    if (!cfg->wrap_360) {
      clampf(&gimbal_target_deg[axis], GIMBAL_IMU_PITCH_MIN_DEG,
             GIMBAL_IMU_PITCH_MAX_DEG);
    }
    gimbal_target_ready[axis] = true;
  }

  float ff_dps = 0.0f;
  if (use_vision_target) {
    if (cfg->wrap_360) {
      gimbal_target_deg[axis] = gimbal_wrap_deg_180(vision_target_deg);
    } else {
      gimbal_target_deg[axis] = vision_target_deg;
      clampf(&gimbal_target_deg[axis], GIMBAL_IMU_PITCH_MIN_DEG,
             GIMBAL_IMU_PITCH_MAX_DEG);
    }
    gimbal_target_ready[axis] = true;
    ff_dps = isfinite(vision_ff_dps) ? vision_ff_dps : 0.0f;
  } else if (!lock_target) {
    float delta_deg = rc_input * cfg->rc_sign * cfg->sensitivity_deg;
    if (cfg->wrap_360) {
      gimbal_target_deg[axis] =
          gimbal_wrap_deg_180(gimbal_target_deg[axis] + delta_deg);
      ff_dps = delta_deg * GIMBAL_CTRL_FREQ_HZ;
    } else {
      delta_deg =
          gimbal_apply_pitch_soft_limit(gimbal_target_deg[axis], delta_deg);
      const float prev_target = gimbal_target_deg[axis];
      gimbal_target_deg[axis] += delta_deg;
      clampf(&gimbal_target_deg[axis], GIMBAL_IMU_PITCH_MIN_DEG,
             GIMBAL_IMU_PITCH_MAX_DEG);
      ff_dps = (gimbal_target_deg[axis] - prev_target) * GIMBAL_CTRL_FREQ_HZ;
    }
  }

  const float err_deg = cfg->wrap_360
                            ? circle_error(gimbal_target_deg[axis], actual_deg,
                                           360.0f)
                            : (gimbal_target_deg[axis] - actual_deg);
  float target_dps =
      PIDCalculate(cfg->location_pid, err_deg, 0.0f) + ff_dps;
  clampf(&target_dps, -cfg->location_pid->MaxOut, cfg->location_pid->MaxOut);
  const float out = PIDCalculate(cfg->speed_pid, target_dps, actual_dps);
  gimbal_check_cmd_err(axis, "陀螺仪闭环写入",
                       gimbal_write_motor_output(axis, out * cfg->motor_sign));

  gimbal_axis_debug_t* dbg = cfg->debug;
  dbg->target_angle_deg = gimbal_target_deg[axis];
  dbg->actual_angle_deg = actual_deg;
  dbg->angle_error_deg = err_deg;
  dbg->target_speed_dps = target_dps;
  dbg->actual_speed_dps = actual_dps;
  dbg->speed_error_dps = target_dps - actual_dps;
  dbg->output_voltage = out;
  dbg->motor_command = gimbal_motors[axis].command;
}

/**
 * @brief 云台纯陀螺仪串级闭环控制（外环欧拉角 + 内环角速度，PITCH 陀螺仪软限位）
 * @param command          遥控器指令快照
 * @param yaw_lock_heading true：YAW 锁住进入该模式时的陀螺仪航向；false：YAW 随右摇杆 X 自由转动
 * @param auto_aim_enable  true：视觉在线且允许控制时由视觉目标角+角速度前馈接管，否则平滑回退手瞄
 * @param telemetry_mode   遥测模式码（1=锁当前航向，2=手瞄自由转动，4=自瞄）
 */
static void gimbal_imu_control(const cmd_rc_t* command, bool yaw_lock_heading,
                               bool auto_aim_enable, uint8_t telemetry_mode) {
  if ((command == NULL) || !isfinite(command->ch.r.x) ||
      !isfinite(command->ch.r.y)) {
    LOG_ERROR("云台计算", "遥控器右摇杆输入非法，云台进入安全停止");
    gimbal_stop();
    return;
  }

  gimbal_imu_state_t imu;
  gimbal_read_imu_state(&imu);
  if (!imu.ready) {
    if (!gimbal_imu_missing_logged) {
      gimbal_imu_missing_logged = true;
      LOG_WARN("云台计算", "DM-IMU-L1 离线或欧拉角/角速度未就绪，云台保持零输出");
    }
    gimbal_stop();
    return;
  }

  if (gimbal_imu_missing_logged) {
    gimbal_imu_missing_logged = false;
    LOG_INFO("云台计算", "DM-IMU-L1 数据已就绪，云台恢复陀螺仪闭环");
  }

  /* 从停机切入使能的首拍复位 PID，刷新 DWT_CNT 防止长停机后首拍 dt 异常冲击 */
  if (gimbal_stop_pid_reset_done) {
    gimbal_reset_all_pids();
    gimbal_stop_pid_reset_done = false;
  }

  vision_snapshot_t snap;
  const bool vision_ctrl =
      auto_aim_enable && (vision != NULL) &&
      Vision_GetSnapshot(vision, &snap) &&
      (snap.data.mode != (uint8_t)VISION_RX_MODE_NO_CTRL);
  const float vision_yaw_deg =
      vision_ctrl ? (snap.data.yaw * GIMBAL_RAD_TO_DEG) : 0.0f;
  const float vision_yaw_ff_dps =
      vision_ctrl ? (snap.data.yaw_vel * GIMBAL_RAD_TO_DEG) : 0.0f;
  const float vision_pitch_deg =
      vision_ctrl ? (snap.data.pitch * GIMBAL_RAD_TO_DEG) : 0.0f;
  const float vision_pitch_ff_dps =
      vision_ctrl ? (snap.data.pitch_vel * GIMBAL_RAD_TO_DEG) : 0.0f;

  const uint32_t now_tick = HAL_GetTick();
  gimbal_apply_axis_imu(GIMBAL_AXIS_YAW, gimbal_apply_deadzone(command->ch.r.x),
                        yaw_lock_heading, vision_ctrl, vision_yaw_deg,
                        vision_yaw_ff_dps, &imu, now_tick);
  gimbal_apply_axis_imu(GIMBAL_AXIS_PITCH,
                        gimbal_apply_deadzone(command->ch.r.y), false,
                        vision_ctrl, vision_pitch_deg, vision_pitch_ff_dps,
                        &imu, now_tick);

  gimbal_update_sim_telemetry(telemetry_mode, &imu);
}

void Gimbal_Mode(void) {
  static gimbal_mode_e last_mode = (gimbal_mode_e)0xFFU;
  gimbal_mode_e mode = GIMBAL_MODE_STOP;
  cmd_rc_t rc_cmd;

  if (!DR16_GetSnapshot(dr16, &rc_cmd)) {
    mode = GIMBAL_MODE_OFFLINE;
    if (mode != last_mode) {
      LOG_WARN("云台计算", "遥控器离线，云台进入停止模式");
      last_mode = mode;
    }
    gimbal_stop();
    return;
  }

  const bool left_switch_enabled =
      (rc_cmd.sw_l == CMD_SW_MID) || (rc_cmd.sw_l == CMD_SW_DOWN);
  if (left_switch_enabled) {
    if (rc_cmd.sw_r == CMD_SW_DOWN) {
      mode = GIMBAL_MODE_AUTO_AIM;
      if (mode != last_mode) {
        LOG_INFO("云台计算", "左非UP且右DOWN：进入自瞄模式（视觉无目标时平滑回退手瞄）");
        last_mode = mode;
      }
      gimbal_imu_control(&rc_cmd, false, true, (uint8_t)mode);
    } else {
      mode = GIMBAL_MODE_FREE;
      if (mode != last_mode) {
        LOG_INFO("云台计算", "左非UP且右非DOWN：进入手瞄模式（YAW/PITCH 右摇杆自由控制）");
        last_mode = mode;
      }
      gimbal_imu_control(&rc_cmd, false, false, (uint8_t)mode);
    }
  } else {
    mode = GIMBAL_MODE_STOP;
    if (mode != last_mode) {
      LOG_INFO("云台计算", "云台进入安全停止模式");
      last_mode = mode;
    }
    gimbal_stop();
  }
}
