#include "imu_485_task.h"

#include "FreeRTOS.h"
#include "comp_utils.h"
#include "imu_rs485.h"
#include "task.h"
#include "usart.h"

IMU485_t* imu_485_device = NULL;

void imu_485_task(void* argument) {
  RM_UNUSED(argument);

  static IMU485_t instance;
  imu485_cfg_t cfg;
  imu_485_cfg_default(&cfg);
  /* 仅轮询 GYRO + EULER 两项且间隔 1 ms：每 2 ms 完成一轮 = 500 Hz，匹配云台控制周期。 */
  cfg.auto_cycle_gap_ms = 1u;
  cfg.auto_rid_mask = (uint8_t)(IMU485_VALID_GYRO | IMU485_VALID_EULER);
  err_t status = imu_485_init_with_cfg(&instance, &huart5, &cfg);
  imu_485_device = &instance;
  instance.thread_alert = xTaskGetCurrentTaskHandle();

  if (status == OK) {
    status = imu_485_start(imu_485_device);
  }
  ASSERT(status == OK);
  if (status != OK) {
    vTaskDelete(NULL);
    return;
  }

  for (;;) {
    imu_485_update(imu_485_device, IMU485_OFFLINE_TIMEOUT_MS);
  }
}
