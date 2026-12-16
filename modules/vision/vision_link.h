#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "FreeRTOS.h"
#include "bsp_uart.h"
#include "comp_cmd.h"
#include "comp_def.h"
#include "task.h"

// ==================== Vision 协议与缓冲常量 ====================

#define VISION_FRAME_HEAD_0 ((uint8_t)'S')   //! 帧头第 0 字节 'S' (0x53)
#define VISION_FRAME_HEAD_1 ((uint8_t)'P')   //! 帧头第 1 字节 'P' (0x50)
#define VISION_TX_FRAME_SIZE (43u)           //! 电控 -> 视觉 GimbalToVision 固定帧长
#define VISION_RX_FRAME_SIZE (29u)           //! 视觉 -> 电控 VisionToGimbal 固定帧长
#define VISION_RX_DMA_BUF_SIZE (128u)        //! RX 循环 DMA 原始接收缓冲长度
#define VISION_RX_FIFO_SIZE (512u)           //! ISR 到任务的环形 FIFO 长度，必须为 2 的幂
#define VISION_OFFLINE_TIMEOUT_MS (500u)     //! 超过该时间未收到合法帧则判定视觉离线

#ifdef __cplusplus
extern "C" {
#endif

// ==================== 协议数据结构 ====================

//! 电控 -> 视觉工作模式枚举（GimbalToVision.mode）。
typedef enum {
  VISION_TX_MODE_IDLE = 0u,        //! 空闲
  VISION_TX_MODE_AUTO_AIM = 1u,    //! 自瞄
  VISION_TX_MODE_SMALL_BUFF = 2u,  //! 小符
  VISION_TX_MODE_BIG_BUFF = 3u,    //! 大符
} vision_tx_mode_e;

//! 视觉 -> 电控控制模式枚举（VisionToGimbal.mode）。
typedef enum {
  VISION_RX_MODE_NO_CTRL = 0u,       //! 不控制云台
  VISION_RX_MODE_CTRL_NO_FIRE = 1u,  //! 控制云台但不开火
  VISION_RX_MODE_CTRL_FIRE = 2u,     //! 控制云台并开火
} vision_rx_mode_e;

//! 电控 -> 视觉发送数据结构（对应 43 字节 GimbalToVision 载荷）。
typedef struct {
  uint8_t mode;           //! 工作模式，见 vision_tx_mode_e
  float q[4];             //! 云台到世界坐标系的单位四元数，顺序 w, x, y, z
  float yaw;              //! 当前云台 yaw 角（rad）
  float yaw_vel;          //! 当前云台 yaw 角速度（rad/s）
  float pitch;            //! 当前云台 pitch 角（rad）
  float pitch_vel;        //! 当前云台 pitch 角速度（rad/s）
  float bullet_speed;     //! 当前弹速（m/s）
  uint16_t bullet_count;  //! 累计发弹数
} vision_tx_data_t;

//! 视觉 -> 电控接收数据结构（对应 29 字节 VisionToGimbal 载荷）。
typedef struct {
  uint8_t mode;     //! 控制模式，见 vision_rx_mode_e
  float yaw;        //! 目标 yaw 角（rad）
  float yaw_vel;    //! 目标 yaw 角速度（rad/s）
  float yaw_acc;    //! 目标 yaw 角加速度（rad/s^2）
  float pitch;      //! 目标 pitch 角（rad）
  float pitch_vel;  //! 目标 pitch 角速度（rad/s）
  float pitch_acc;  //! 目标 pitch 角加速度（rad/s^2）
} vision_rx_data_t;

//! 视觉串口收发诊断统计。
typedef struct {
  uint32_t rx_ok_count;        //! 接收并校验通过的有效帧总数
  uint32_t rx_crc_err_count;   //! 帧头匹配但 CRC16 校验失败的次数
  uint32_t rx_invalid_count;   //! CRC 通过但模式或浮点值非法的次数
  uint32_t rx_overflow_count;  //! ISR -> 任务软件 FIFO 溢出丢弃的字节数
  uint32_t rx_uart_err_count;  //! UART 硬件错误触发 RX DMA 重启的次数
  uint32_t tx_ok_count;        //! 成功提交到 TX DMA 的帧数
  uint32_t tx_err_count;       //! TX 提交失败的次数
} vision_stats_t;

//! 供业务任务读取的视觉接收只读快照。
typedef struct {
  vision_rx_data_t data;  //! 最新有效控制指令；离线时清零
  bool online;            //! 当前是否在线（曾收到有效帧且未超 VISION_OFFLINE_TIMEOUT_MS）
  uint32_t last_rx_ms;    //! 最近一帧合法接收的 HAL_GetTick() 时间戳
  vision_stats_t stats;   //! 收发统计快照
} vision_snapshot_t;

//! 视觉通信对象。
//! TX 使用变长帧 DMA 发送 43 字节姿态帧，RX 使用循环 DMA + 环形 FIFO 在任务上下文解包 29 字节指令帧。
typedef struct {
  TaskHandle_t thread_alert;                 //! 接收事件通知的 FreeRTOS 任务句柄
  vision_rx_data_t rx_data;                  //! 最近一次合法解析的视觉控制指令
  bool online_;                              //! 最近周期视觉是否在线
  bool has_valid_rx_;                        //! 启动后是否至少收到过一帧合法数据
  bool started_;                             //! 收发 DMA 是否已启动
  uint32_t last_rx_ms_;                      //! 最近一帧合法接收时间戳（ms）
  STM32UARTFrameTx_t uart_send_;             //! 视觉帧发送通道
  STM32UART_t uart_receive_;                 //! 视觉帧接收通道
  err_t tx_init_error_;                      //! TX BSP 初始化结果，Start 前保留
  err_t rx_init_error_;                      //! RX BSP 初始化结果，Start 前保留
  uint8_t rx_frame_[VISION_RX_FRAME_SIZE];   //! 流式拼帧缓存
  uint16_t rx_frame_len_;                    //! 当前已拼字节数
  vision_stats_t stats_;                     //! 内部收发统计
} Vision_t;

// ==================== 公有接口 ====================

//! 初始化 Vision 对象，绑定 UART 句柄和收发 DMA 缓冲。
err_t Vision_Init(Vision_t *self, UART_HandleTypeDef *uart_handle);
//! 启动视觉 TX/RX DMA 通道。
err_t Vision_Start(Vision_t *self);
//! 任务周期入口：等待 RX 通知、排空 FIFO、流式解包 29 字节帧并维护离线与 UART 恢复。
void Vision_Update(Vision_t *self, uint32_t timeout_ms);
//! 按小端 packed 格式打包并发送 43 字节 GimbalToVision 帧。
err_t Vision_Send(Vision_t *self, const vision_tx_data_t *tx_data);
//! 临界区安全读取最新视觉接收快照；返回当前是否在线。
bool Vision_GetSnapshot(const Vision_t *self, vision_snapshot_t *out);
//! 将 ZYX 欧拉角（rad）转换为单位四元数（w, x, y, z）。
void Vision_EulerRadToQuat(float roll_rad, float pitch_rad, float yaw_rad,
                           float q_out[4]);
//! 从单位四元数（w, x, y, z）反解 ZYX 欧拉角 yaw 与 pitch（rad）。
void Vision_QuatToYawPitchRad(const float q[4], float *yaw_rad,
                              float *pitch_rad);

#ifdef __cplusplus
}
#endif
