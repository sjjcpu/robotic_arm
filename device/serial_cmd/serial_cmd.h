#ifndef DM_SERIAL_CMD_H
#define DM_SERIAL_CMD_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @file  serial_cmd.h
 * @brief 上位机（网页界面）通过串口发来的文本命令
 *
 * 与主臂的二进制位置帧共用同一个串口接收缓冲：
 * 二进制帧以 0xA5 0x5A 开头，由 SlaveLink 解析；
 * 文本命令是可见 ASCII + '\n'，由本模块解析。两者互不干扰。
 *
 * ## 命令（每行一条，'\n' 结尾）
 *
 * | 命令 | 作用 |
 * |---|---|
 * | `M` | 切到**手动模式**（界面控制，不再跟随主臂） |
 * | `F` | 切回**跟随模式**（跟主臂） |
 * | `E` / `D` | 全部使能 / 全部失能 |
 * | `Z` | 把当前位置记成零点 |
 * | `X` | 释放（kp=kd=tor=0，电机松手） |
 * | `G <kp> <kd>` | 设置位置增益 |
 * | `J <i> <rad>` | 设置第 i 个关节（1..7 = J1..J7，8 = 末端执行器）的目标角 |
 * | `A <r1> ... <r8>` | 一次性设置 8 个目标角 |
 * | `?` | 立刻回一帧状态 |
 * | `T <0/1>` | 状态流开关（默认开，10 Hz） |
| `W <0/1>` | 重力前馈开关（0=纯位置环，1=位置环+重力补偿）|
| `C` | 采一重力自标定样本（角度+力矩+速度）|
| `K` | 清空采样 |
 *
 * ## 状态行（ASCII，'\n' 结尾）
 *
 * ```
 * S,<模式>,<kp>,<kd>,<使能数>,<q1..q8 实测>,<t1..t8 力矩>,<在线位图 hex>
 * ```
 *
 * 模式：M = 手动，F = 跟随。角度单位 rad，力矩 N·m。
 */

/** 最多控几个关节（从臂 = 7 关节 + 末端执行器，共 8 个） */
#define SERIAL_CMD_MAX_JOINTS 8u

/** 状态流的发送周期（毫秒） */
#define SERIAL_CMD_STATUS_PERIOD_MS 100u

/** 单行命令的最大长度（超过就丢弃） */
#define SERIAL_CMD_LINE_MAX 96u

/** @brief 初始化（清缓冲，默认跟随模式、状态流开启）。 */
void SerialCmd_Init(void);

/**
 * @brief 喂一个收到的字节（在串口读取循环里调用）。
 * @param b 字节
 */
void SerialCmd_Feed(uint8_t b);

/**
 * @brief 处理已完成的命令 + 定时发状态（1 kHz 循环里调用）。
 * @param now_ms 当前时刻
 */
void SerialCmd_Poll(uint32_t now_ms);

/** 运行模式 */
#define SERIAL_CMD_MODE_FOLLOW 0u   /**< 跟随主臂 */
#define SERIAL_CMD_MODE_MANUAL 1u   /**< 界面手动位置控制 */
#define SERIAL_CMD_MODE_COMP   2u   /**< 只输出重力补偿（无位置环，可手推）*/

/**
 * @brief 把手动目标同步成当前实测位置。
 *
 * 回放结束、模式切换时调用，避免手臂退回旧目标。
 */
void SerialCmd_SyncTargets(void);

/** @brief 当前模式（SERIAL_CMD_MODE_*）。 */
uint8_t SerialCmd_GetMode(void);

/** @brief 是否处于手动模式。 */
bool SerialCmd_IsManual(void);

/**
 * @brief 取手动模式下的目标角。
 * @param q   输出数组
 * @param max 最多取几个
 * @retval 实际写入个数
 */
uint8_t SerialCmd_GetTargets(float *q, uint8_t max);

/** @brief 当前的 kp / kd（界面可调）。 */
/** @brief 采样平滑节拍（电机任务 1 kHz 调用）。 */
void SerialCmd_CalTick(uint32_t now_ms);

/** @brief 回放期间是否开重力补偿。 */
bool SerialCmd_IsPlayFf(void);

/** @brief 学习到的补偿修正量（各关节）。 */
float SerialCmd_GetFfTrim(uint8_t j);

/** @brief 重力补偿力度系数（1.0 = 拟合值）。 */
float SerialCmd_GetFfScale(void);

/** @brief 重力前馈是否开启（界面「重力补偿」按钮控制）。 */
bool SerialCmd_IsFfEnabled(void);

float SerialCmd_GetKp(void);
float SerialCmd_GetKd(void);

#ifdef __cplusplus
}
#endif

#endif /* DM_SERIAL_CMD_H */
