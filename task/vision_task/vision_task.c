#include "vision_task.h"

#include <math.h>
#include <stdbool.h>

#include "FreeRTOS.h"
#include "bsp_log.h"
#include "comp_utils.h"
#include "imu_485_task.h"
#include "task.h"
#include "usart.h"

#ifndef LOG_DEBUG
#define LOG_DEBUG(tag, format, ...) LOGTASK(format, ##__VA_ARGS__)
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

// ==================== 视觉任务运行参数 ====================

#define VISION_TX_PERIOD_MS (10u)      //! 电控 -> 视觉姿态帧发送周期（ms，100Hz）
#define VISION_LOG_PERIOD_MS (1000u)   //! RTT 状态摘要打印周期（ms）
#define VISION_STATUS_LOG_ENABLED (0u) //! 1=周期打印视觉TX/RX状态到RTT，0=静默
#define VISION_IMU_TIMEOUT_MS (200u)   //! RS485 IMU 姿态有效超时时间（ms）
#define VISION_DEG_TO_RAD (0.0174532925f)
#define VISION_RAD_TO_DEG (57.2957795f)

//! 全局视觉通信对象指针，供其他业务模块只读读取最新视觉指令快照。
Vision_t *vision = NULL;

// ==================== 任务内部辅助函数 ====================

//! 从 RS485 IMU（DM-IMU-L1）读取实时姿态快照，填充 43 字节 GimbalToVision 发送载荷。
static void VisionTask_FillTxFromImu485(vision_tx_data_t *tx_out,
                                        const char **q_source_out)
{
  *tx_out = (vision_tx_data_t){
      .mode = (uint8_t)VISION_TX_MODE_AUTO_AIM,
      .q = {1.0f, 0.0f, 0.0f, 0.0f},
      .yaw = 0.0f,
      .yaw_vel = 0.0f,
      .pitch = 0.0f,
      .pitch_vel = 0.0f,
      .bullet_speed = 0.0f,
      .bullet_count = 0u,
  };
  *q_source_out = "DEFAULT";

  if ((imu_485_device == NULL) || (imu_485_device->init_error_ != OK)) {
    return;
  }

  dm_imu_t_t imu_snapshot;
  imu485_meta_t imu_meta;
  bool imu_online = false;
  taskENTER_CRITICAL();
  imu_online = imu_485_device->online_;
  imu_meta = imu_485_device->meta;
  imu_snapshot = imu_485_device->data;
  taskEXIT_CRITICAL();

  if (!imu_online) {
    return;
  }

  const uint32_t now_ms = HAL_GetTick();
  const bool euler_fresh =
      ((imu_meta.valid & IMU485_VALID_EULER) != 0u) &&
      ((uint32_t)(now_ms - imu_meta.t_euler_ms) <= VISION_IMU_TIMEOUT_MS) &&
      isfinite(imu_snapshot.roll) && isfinite(imu_snapshot.pitch) &&
      isfinite(imu_snapshot.yaw);

  const bool quat_ready =
      ((imu_meta.valid & IMU485_VALID_QUAT) != 0u) &&
      ((uint32_t)(now_ms - imu_meta.t_quat_ms) <= VISION_IMU_TIMEOUT_MS);
  const bool quat_finite =
      quat_ready && isfinite(imu_snapshot.quaternion[0]) &&
      isfinite(imu_snapshot.quaternion[1]) &&
      isfinite(imu_snapshot.quaternion[2]) &&
      isfinite(imu_snapshot.quaternion[3]);
  const float quat_norm_sq =
      quat_finite
          ? ((imu_snapshot.quaternion[0] * imu_snapshot.quaternion[0]) +
             (imu_snapshot.quaternion[1] * imu_snapshot.quaternion[1]) +
             (imu_snapshot.quaternion[2] * imu_snapshot.quaternion[2]) +
             (imu_snapshot.quaternion[3] * imu_snapshot.quaternion[3]))
          : 0.0f;
  const bool quat_valid =
      quat_finite && (quat_norm_sq >= 0.25f) && (quat_norm_sq <= 4.0f);

  if (quat_valid) {
    const float inv_norm = 1.0f / sqrtf(quat_norm_sq);
    tx_out->q[0] = imu_snapshot.quaternion[0] * inv_norm;
    tx_out->q[1] = imu_snapshot.quaternion[1] * inv_norm;
    tx_out->q[2] = imu_snapshot.quaternion[2] * inv_norm;
    tx_out->q[3] = imu_snapshot.quaternion[3] * inv_norm;
    *q_source_out = "QUAT";
  } else if (euler_fresh) {
    Vision_EulerRadToQuat(imu_snapshot.roll * VISION_DEG_TO_RAD,
                          imu_snapshot.pitch * VISION_DEG_TO_RAD,
                          imu_snapshot.yaw * VISION_DEG_TO_RAD, tx_out->q);
    *q_source_out = "EULER";
  }

  if (euler_fresh) {
    tx_out->yaw = imu_snapshot.yaw * VISION_DEG_TO_RAD;
    tx_out->pitch = imu_snapshot.pitch * VISION_DEG_TO_RAD;
  } else if (quat_valid) {
    Vision_QuatToYawPitchRad(tx_out->q, &tx_out->yaw, &tx_out->pitch);
  }

  const bool gyro_fresh =
      ((imu_meta.valid & IMU485_VALID_GYRO) != 0u) &&
      ((uint32_t)(now_ms - imu_meta.t_gyro_ms) <= VISION_IMU_TIMEOUT_MS);
  if (gyro_fresh) {
    if (isfinite(imu_snapshot.gyro[2])) {
      tx_out->yaw_vel = imu_snapshot.gyro[2];
    }
    if (isfinite(imu_snapshot.gyro[1])) {
      tx_out->pitch_vel = imu_snapshot.gyro[1];
    }
  }
}

//! 周期性输出视觉收发状态摘要到 RTT（采用定点整数格式以兼容 SEGGER RTT）。
static void VisionTask_LogStatus(const vision_tx_data_t *tx_data,
                                 const char *q_source)
{
#if VISION_STATUS_LOG_ENABLED
  vision_snapshot_t snap;
  (void)Vision_GetSnapshot(vision, &snap);

  LOG_INFO("视觉TX",
           "mode=%u src=%s q_x1000=[%d,%d,%d,%d] yaw_deg_x100=%d "
           "pitch_deg_x100=%d yaw_vel_mrad=%d pitch_vel_mrad=%d",
           (unsigned)tx_data->mode, q_source,
           (int)(tx_data->q[0] * 1000.0f), (int)(tx_data->q[1] * 1000.0f),
           (int)(tx_data->q[2] * 1000.0f), (int)(tx_data->q[3] * 1000.0f),
           (int)(tx_data->yaw * VISION_RAD_TO_DEG * 100.0f),
           (int)(tx_data->pitch * VISION_RAD_TO_DEG * 100.0f),
           (int)(tx_data->yaw_vel * 1000.0f),
           (int)(tx_data->pitch_vel * 1000.0f));

  LOG_INFO("视觉RX",
           "online=%u mode=%u yaw_deg_x100=%d pitch_deg_x100=%d "
           "yaw_vel_mrad=%d pitch_vel_mrad=%d ok=%u crc_err=%u inv=%u "
           "ovf=%u uart_err=%u",
           snap.online ? 1u : 0u, (unsigned)snap.data.mode,
           (int)(snap.data.yaw * VISION_RAD_TO_DEG * 100.0f),
           (int)(snap.data.pitch * VISION_RAD_TO_DEG * 100.0f),
           (int)(snap.data.yaw_vel * 1000.0f),
           (int)(snap.data.pitch_vel * 1000.0f),
           (unsigned)snap.stats.rx_ok_count,
           (unsigned)snap.stats.rx_crc_err_count,
           (unsigned)snap.stats.rx_invalid_count,
           (unsigned)snap.stats.rx_overflow_count,
           (unsigned)snap.stats.rx_uart_err_count);
#else
  RM_UNUSED(tx_data);
  RM_UNUSED(q_source);
#endif
}

// ==================== FreeRTOS 任务入口 ====================

//! 视觉 FreeRTOS 任务：初始化 USART6 双向 DMA，实时解包视觉指令并定周期发送云台姿态。
void vision_task(void *argument)
{
  RM_UNUSED(argument);

  LOG_DEBUG("视觉任务", "任务开始初始化视觉通信 (USART6)");
  static Vision_t vision_instance;  // 静态存储，保证任务整个生命周期内有效。
  err_t status = Vision_Init(&vision_instance, &huart6);
  vision = &vision_instance;
  vision->thread_alert = xTaskGetCurrentTaskHandle();

  if (status == OK) {
    status = Vision_Start(vision);
  }
  if (status != OK) {
    LOG_ERROR("视觉任务", "USART6视觉通信启动失败，错误码=%d", (int)status);
    VERIFY(status == OK);
    vTaskDelete(NULL);
    return;
  }

  LOG_INFO("视觉任务",
           "USART6视觉通信已启动，发送周期=%ums，离线超时=%ums",
           (unsigned)VISION_TX_PERIOD_MS, (unsigned)VISION_OFFLINE_TIMEOUT_MS);

  uint32_t next_tx_ms = HAL_GetTick();
  uint32_t last_tx_err_log_ms = 0u;
  uint32_t last_status_log_ms = 0u;
  bool status_logged = false;
  err_t last_tx_error = OK;

  for (;;) {
    const uint32_t now_ms = HAL_GetTick();
    const int32_t remain_ms = (int32_t)(next_tx_ms - now_ms);
    if (remain_ms > 0) {
      Vision_Update(vision, (uint32_t)remain_ms);
      continue;
    }

    /* 到达发送时刻：先非阻塞排空最新 RX 字节，再发送当前 RS485 IMU 姿态帧。 */
    Vision_Update(vision, 0u);

    vision_tx_data_t tx_data;
    const char *q_source = "DEFAULT";
    VisionTask_FillTxFromImu485(&tx_data, &q_source);

    status = Vision_Send(vision, &tx_data);
    const uint32_t tx_done_ms = HAL_GetTick();
    if ((status != OK) &&
        ((status != last_tx_error) ||
         ((uint32_t)(tx_done_ms - last_tx_err_log_ms) >=
          VISION_LOG_PERIOD_MS))) {
      LOG_WARN("视觉任务", "USART6视觉帧发送失败，错误码=%d", (int)status);
      last_tx_error = status;
      last_tx_err_log_ms = tx_done_ms;
    } else if (status == OK) {
      last_tx_error = OK;
    }

    if (!status_logged ||
        ((uint32_t)(tx_done_ms - last_status_log_ms) >= VISION_LOG_PERIOD_MS)) {
      VisionTask_LogStatus(&tx_data, q_source);
      last_status_log_ms = tx_done_ms;
      status_logged = true;
    }

    next_tx_ms += VISION_TX_PERIOD_MS;
    if ((int32_t)(HAL_GetTick() - next_tx_ms) >= (int32_t)VISION_TX_PERIOD_MS) {
      next_tx_ms = HAL_GetTick() + VISION_TX_PERIOD_MS;
    }
  }
}

//! 覆盖 CubeMX freertos.c 中的 __weak version_task，无需改 .ioc 即可拉起视觉任务。
void version_task(void *argument)
{
  vision_task(argument);
}
