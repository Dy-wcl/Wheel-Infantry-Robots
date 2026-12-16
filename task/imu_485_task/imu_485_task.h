#pragma once

#include "imu_rs485.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 全局 IMU485 实例指针，由 imu_485_task 在任务启动时填充；未启动时为 NULL。 */
extern IMU485_t* imu_485_device;

void imu_485_task(void* argument);

#ifdef __cplusplus
}
#endif
