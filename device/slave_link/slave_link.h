#ifndef DM_SLAVE_LINK_H
#define DM_SLAVE_LINK_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @file  slave_link.h
 * @brief 从臂：接收主臂发来的位置同步帧（UART1 中断接收）
 *
 * 帧格式必须与主臂 device/master_link/master_link.h 完全一致：
 *
 *   偏移  长度  内容
 *   0     2    帧头 0xA5 0x5A
 *   2     1    协议版本（0x01）
 *   3     1    关节数（当前 7）
 *   4     1    序号
 *   5     14   q0..q6，每关节 int16，单位 0.001 rad
 *   19    2    CRC16-CCITT（覆盖偏移 2..18）
 *
 * 用法：
 *     SlaveLink_Init();
 *     for (;;) {
 *         SlaveLink_Poll(now_ms);
 *         if (SlaveLink_IsAlive(now_ms)) {
 *             SlaveLink_GetPositions(q, 7);
 *             ... 下发给关节 ...
 *         }
 *         osDelay(1);
 *     }
 */

/** 帧头 */
#define SLAVE_LINK_HEAD0 0xA5u
#define SLAVE_LINK_HEAD1 0x5Au
/** 协议版本 */
#define SLAVE_LINK_VERSION 0x01u
/** 位置量化：1 LSB = 0.001 rad */
#define SLAVE_LINK_POS_SCALE 0.001f
/** 一帧长度 */
#define SLAVE_LINK_FRAME_LEN 21u
/** 最多几个关节 */
#define SLAVE_LINK_MAX_JOINTS 7u

/** 判定链路断开的超时（毫秒）：超过这么久没收到有效帧就认为主臂没在发 */
#define SLAVE_LINK_TIMEOUT_MS 100u

/** @brief 初始化接收（启动串口中断）。 */
void SlaveLink_Init(void);
void SlaveLink_ResetParser(void);
uint16_t SlaveLink_Crc16(const uint8_t *data, uint16_t len);

/**
 * @brief 解析收到的字节（放进 1 kHz 循环里调，非阻塞）。
 * @param now_ms 当前时刻（毫秒）
 */
void SlaveLink_Poll(uint32_t now_ms);

/**
 * @brief 喂一个字节（与 SerialCmd 共用同一个串口缓冲时用这个）。
 * @param b      字节
 * @param now_ms 当前时刻（用于帧超时判断）
 */
void SlaveLink_Feed(uint8_t b, uint32_t now_ms);

/**
 * @brief 链路是否还活着（最近 SLAVE_LINK_TIMEOUT_MS 内收到过有效帧）。
 * @param now_ms 当前时刻（毫秒）
 */
bool SlaveLink_IsAlive(uint32_t now_ms);

/**
 * @brief 取最近一帧的关节角。
 * @param q   输出数组（单关节角，rad）
 * @param max 最多取几个
 * @retval 实际写入的个数
 */
uint8_t SlaveLink_GetPositions(float *q, uint8_t max);

/** @brief 累计收到的有效帧数。 */
uint32_t SlaveLink_GetFrameCount(void);

/** @brief 累计 CRC/长度错误的帧数。 */
uint32_t SlaveLink_GetErrorCount(void);

#ifdef __cplusplus
}
#endif

#endif /* DM_SLAVE_LINK_H */
