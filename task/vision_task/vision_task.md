# vision_task

视觉串口通信任务。初始化 `USART6` 上的视觉双向 DMA 收发，实时解包视觉回传的 29 字节控制帧，并按固定周期发送 RS485 IMU（DM-IMU-L1）姿态帧。

## 任务流程

```c
void vision_task(void *argument) {
  static Vision_t vision_instance;
  err_t status = Vision_Init(&vision_instance, &huart6);
  vision = &vision_instance;
  vision->thread_alert = xTaskGetCurrentTaskHandle();

  if (status == OK) status = Vision_Start(vision);
  if (status != OK) { VERIFY(status == OK); vTaskDelete(NULL); return; }

  for (;;) {
    /* 未到发送时刻前阻塞等待 RX 通知（收到视觉字节立刻解包），到点后发送姿态帧。 */
  }
}
```

## 对外接口

| 接口 | 说明 |
| --- | --- |
| `void vision_task(void *argument)` | 视觉通信任务主入口 |
| `void version_task(void *argument)` | 覆盖 CubeMX `freertos.c` 中的 `__weak version_task`，直接转调 `vision_task` |
| `Vision_t *vision` | 全局对象指针，云台与发射模块经 `Vision_GetSnapshot(vision, &snap)` 只读读取最新目标快照 |

## 依赖模块

- `modules/vision`（`vision_link.h/.c`）：43 字节打包、29 字节流式解包、CRC16 校验（`crc_ref`）与 UART DMA 通道（`bsp_uart`）
- `task/imu_485_task`（`imu_485_device`）：读取 RS485 DM-IMU-L1 姿态与角速度数据
- `Core/Src/usart.c`：`huart6`（`USART6`，`115200 8N1`）

## 注意事项

- 当前采集 RS485 IMU 的四元数（无有效四元数时自动由欧拉角换算）、`yaw / pitch`（已转弧度）和 `gyro[2] / gyro[1]`（rad/s）；`mode` 暂固定为 `1`（自瞄），`bullet_speed` 与 `bullet_count` 暂填 `0`。
- 当前发送周期为 `VISION_TX_PERIOD_MS = 10 ms`（100 Hz），视觉离线超时为 `VISION_OFFLINE_TIMEOUT_MS = 500 ms`。
- 接收解码结果已接入云台自瞄（`gimbal_control.c`）与发射自瞄开火（`shoot_control.c`）；RTT 周期状态日志默认关闭（`VISION_STATUS_LOG_ENABLED = 0`）。
