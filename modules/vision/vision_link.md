# Vision (`vision_link`)

轮腿步兵云台与视觉主机（`sp_vision_25` 串口协议）的双向 UART 通信与协议编解码模块。

## 协议格式

串口当前使用 `USART6`，`115200, 8N1`，无流控；所有多字节字段按小端紧凑排列（逐字节编解码，不做结构体内存直接拷贝）；CRC16 使用 `crc_ref`（反射多项式 `0x8408`、初值 `0xFFFF`、低字节在前）。

- **电控 → 视觉（43 字节 `GimbalToVision`）**：`SP`（2B）+ `mode`（1B：0 空闲 / 1 自瞄 / 2 小符 / 3 大符）+ `q[4]`（16B：`w,x,y,z`）+ `yaw / yaw_vel / pitch / pitch_vel / bullet_speed`（20B `float`）+ `bullet_count`（2B `uint16`）+ `crc16`（2B）。
- **视觉 → 电控（29 字节 `VisionToGimbal`）**：`SP`（2B）+ `mode`（1B：0 不控 / 1 控不开火 / 2 控并开火）+ `yaw / yaw_vel / yaw_acc / pitch / pitch_vel / pitch_acc`（24B `float`）+ `crc16`（2B）。

## 实现机制

- **TX**：使用 `STM32UARTFrameTx_*` 变长帧双缓冲 DMA 发送；打包时自动过滤 `NaN/Inf` 并对四元数归一化（零四元数回退为 `[1, 0, 0, 0]`）。
- **RX**：使用 `STM32UART_*` 循环 DMA + `512` 字节软件环形 FIFO；ISR 写入 FIFO 后经 `SIGNAL_VISION_RAW_READY`（`1u << 12`）唤醒任务。
- **流式解包与恢复**：`Vision_Update()` 在任务上下文逐字节拼帧并做 `Verify_CRC16_Check_Sum()` 校验，CRC 失败时在当前 29 字节内滑窗重同步（防假帧头丢帧）；同时校验 `mode <= 2` 与所有 `float` 为有限值；FIFO 溢出或 UART 硬件错误时清空半帧并自动重启 RX DMA。
- **离线保护**：超过 `VISION_OFFLINE_TIMEOUT_MS`（当前 `500 ms`）未收到合法帧时自动标记离线并清零指令；外部业务任务统一通过 `Vision_GetSnapshot()` 在临界区内原子读取快照。
