#ifndef DM_CAN_H
#define DM_CAN_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define CAN_MAX_DLC 8u

/**
 * 板子上两个电机口各带一路 CAN：
 *   P7(XT30) -> CAN1 -> PD0=RX / PD1=TX
 *   P8(XT30) -> CAN2 -> PB5=RX / PB6=TX
 * 两路位时序完全一致（HSE 24 MHz -> 1 Mbps）。
 */
typedef enum {
    CAN_BUS_1 = 0,
    CAN_BUS_2,
    CAN_BUS_COUNT
} can_bus_t;

/** 与硬件无关的一帧数据（标准帧 + 0..8 字节） */
typedef struct {
    uint32_t id;
    uint8_t len;
    uint8_t data[CAN_MAX_DLC];
} can_frame_t;

/** @brief 启动指定总线：装全接收滤波器并进入 Normal 模式。 */
void can_init(can_bus_t bus);

/** @brief 从指定总线发一帧标准帧。 */
bool can_send(can_bus_t bus, uint32_t id, const uint8_t *data, uint8_t len);

/** @brief 从指定总线取一帧，非阻塞。 */
bool can_receive(can_bus_t bus, can_frame_t *frame);

/**
 * @brief 指定总线的发送错误计数（TEC）。
 *
 * 发出去没人 ACK 时会涨，用于判断"总线上到底有没有人应答"。
 */
uint8_t can_tx_error_count(can_bus_t bus);

#ifdef __cplusplus
}
#endif

#endif /* DM_CAN_H */
