#ifndef DM_TELEMETRY_H
#define DM_TELEMETRY_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 单帧最大通道数 */
#define TELEMETRY_MAX_CHANNELS 16u

/** 单关节点名上报的最大字节数（含行尾换行） */
#define TELEMETRY_JOINT_BYTES 128u

/** 一次最多打包多少个关节 */
#define TELEMETRY_JOINTS_MAX 8u

/** 多关节一帧的最大字节数（需 <= UART_DMA_BUF_SIZE） */
#define TELEMETRY_MULTI_BYTES 512u

/*
 * 两种通用格式，适配常见波形上位机：
 *   1) 文本 CSV   1.234,5.678,-0.012\n      人可读、通道数随意
 *   2) 二进制     n x float(小端) + 00 00 80 7F   省带宽、抓包不可读
 */
void Telemetry_SendCsv(const float *values, uint8_t count);
void Telemetry_SendBinary(const float *values, uint8_t count);
void Telemetry_Print(const char *text);

/* ============================================================
 *  关节信息上报（串口1 + DMA）
 *
 *  三个函数的参数顺序统一为：个数 → 字段掩码 → 关节号(可变)
 *  个数传 1 就是单个关节，传 N 就是多个关节。
 * ============================================================ */

/**
 * @brief 要上报的关节字段，可按位组合。
 *
 * 例：只看位置和力矩
 *     Telemetry_SendJoint(1u, JOINT_INFO_POS | JOINT_INFO_TOR, JOINT_J2);
 */
typedef enum {
    JOINT_INFO_POS    = 0x01u, /**< 实测位置 rad */
    JOINT_INFO_VEL    = 0x02u, /**< 实测速度 rad/s */
    JOINT_INFO_TOR    = 0x04u, /**< 实测力矩 N·m */
    JOINT_INFO_TARGET = 0x08u, /**< 目标位置 rad */
    JOINT_INFO_FAULT  = 0x10u, /**< 驱动器故障码 */
    JOINT_INFO_ONLINE = 0x20u, /**< 是否在线 0/1 */
    JOINT_INFO_ALL    = 0x3Fu, /**< 全部字段 */
} joint_info_t;

/**
 * @brief 发送一个或多个关节的信息，文本格式（每个关节一行）。
 *
 * @param count  关节个数，1..TELEMETRY_JOINTS_MAX
 * @param fields JOINT_INFO_* 的按位或
 * @param ...    关节编号，共 count 个（0 起，显示为 J1..Jn）
 * @retval true  已交给 DMA
 * @retval false 参数非法，或上一帧还没发完（丢一帧无妨）
 *
 * 用法（单个）：
 *     Telemetry_SendJoint(1u, JOINT_INFO_ALL, JOINT_J1);
 *
 * 用法（多个）：
 *     Telemetry_SendJoint(3u, JOINT_INFO_POS, JOINT_J1, JOINT_J3, JOINT_J5);
 *
 * 输出：
 *     J1 pos=1.234 vel=-0.012 tor=0.005 trg=1.200 fault=1 on=1
 *     J3 pos=3.500 vel=-0.020 tor=0.002 trg=3.500 fault=1 on=1
 */
bool Telemetry_SendJoint(uint8_t count, uint32_t fields, ...);

/**
 * @brief 同上，但输出纯数值 CSV，所有关节拼成一行（波形上位机用）。
 *
 * 用法：
 *     Telemetry_SendJointCsv(1u, JOINT_INFO_POS | JOINT_INFO_VEL, JOINT_J2);
 *     Telemetry_SendJointCsv(3u, JOINT_INFO_POS, JOINT_J1, JOINT_J2, JOINT_J3);
 *
 * 输出（3 个关节，位置+速度）：
 *     1.234,-0.012,2.111,0.003,3.500,-0.020
 */
bool Telemetry_SendJointCsv(uint8_t count, uint32_t fields, ...);

/**
 * @brief 同上，但输出二进制帧（最省带宽）。
 *
 * 帧格式：每个字段 4 字节小端 float，按关节顺序排列，末尾 00 00 80 7F。
 *
 * 用法：
 *     Telemetry_SendJointBinary(2u, JOINT_INFO_POS, JOINT_J1, JOINT_J2);
 *
 * 字节数 = count × 字段数 × 4 + 4。
 */
bool Telemetry_SendJointBinary(uint8_t count, uint32_t fields, ...);

#ifdef __cplusplus
}
#endif

#endif /* DM_TELEMETRY_H */
