/**
 * @file  can.c
 * @brief 两路 CAN 字节级收发（CAN1: PD0/PD1，CAN2: PB5/PB6，均 1 Mbps）
 *
 * 位时序由 CubeMX 配好，这里只做三件事：装滤波器、启动、收发。
 * 用轮询而不是中断：控制环本来就是定时跑的，一次把 FIFO 取空即可。
 */
#include "can.h"

#include "fdcan.h"

#define CAN_TX_RETRY 20u

/**
 * @brief 总线号转换成 HAL 句柄。
 * @param bus CAN_BUS_1 / CAN_BUS_2
 * @retval 对应的 FDCAN 句柄（非法值返回 hfdcan1）
 */
static FDCAN_HandleTypeDef *can_handle(can_bus_t bus)
{
    return (bus == CAN_BUS_2) ? &hfdcan2 : &hfdcan1;
}

/**
 * @brief 启动指定总线。
 * @param bus CAN_BUS_1（P7 电机口）/ CAN_BUS_2（P8 电机口）
 *
 * 装一个"掩码全 0"的标准帧滤波器，即接收总线上所有数据帧到 FIFO0；
 * 具体归属由上层按 ID 分发。最后调用 HAL_FDCAN_Start 进入 Normal 模式。
 */
void can_init(can_bus_t bus)
{
    FDCAN_HandleTypeDef *h = can_handle(bus);
    FDCAN_FilterTypeDef filter = {0};

    if (bus >= CAN_BUS_COUNT) {
        return;
    }

    /* HAL computes exclusive end addresses before either bus is started.
     * Refuse overlapping RAM even after a CubeMX regeneration. */
    if (hfdcan1.msgRam.StandardFilterSA < hfdcan2.msgRam.EndAddress &&
        hfdcan2.msgRam.StandardFilterSA < hfdcan1.msgRam.EndAddress) {
        Error_Handler();
        return;
    }

    /* 掩码全 0 = 接收总线上所有标准帧；属于谁由上层按 ID 分发 */
    filter.IdType = FDCAN_STANDARD_ID;
    filter.FilterIndex = 0;
    filter.FilterType = FDCAN_FILTER_MASK;
    filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    filter.FilterID1 = 0x000;
    filter.FilterID2 = 0x000;
    if (HAL_FDCAN_ConfigFilter(h, &filter) != HAL_OK) Error_Handler();

    if (HAL_FDCAN_ConfigGlobalFilter(h,
                                       FDCAN_ACCEPT_IN_RX_FIFO0, FDCAN_ACCEPT_IN_RX_FIFO0,
                                       FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK) Error_Handler();

    if (HAL_FDCAN_Start(h) != HAL_OK) Error_Handler();
}

/**
 * @brief 发一帧标准数据帧（经典 CAN）。
 * @param bus  目标总线
 * @param id   11 位标准帧 ID
 * @param data 数据指针，长度由 len 指定
 * @param len  0..8
 * @retval true = 已进 TX FIFO；false = 参数非法或 FIFO 持续满（重试 20 次）
 * @note  自动重传已在 CubeMX 里关闭，所以对空地址发送会失败一次就放弃，
 *        不会把 FIFO 卡死。
 */
bool can_send(can_bus_t bus, uint32_t id, const uint8_t *data, uint8_t len)
{
    FDCAN_HandleTypeDef *h = can_handle(bus);
    FDCAN_TxHeaderTypeDef tx = {0};

    if ((bus >= CAN_BUS_COUNT) || (data == 0) || (len > CAN_MAX_DLC)) {
        return false;
    }

    tx.Identifier = id & 0x7FFu;
    tx.IdType = FDCAN_STANDARD_ID;
    tx.TxFrameType = FDCAN_DATA_FRAME;
    tx.DataLength = len;
    tx.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    tx.BitRateSwitch = FDCAN_BRS_OFF;
    tx.FDFormat = FDCAN_CLASSIC_CAN;
    tx.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    tx.MessageMarker = 0u;

    /* 队列满通常是总线没通（没接终端电阻/没接从站），短暂重试后放弃 */
    for (uint32_t i = 0u; i < CAN_TX_RETRY; i++) {
        if (HAL_FDCAN_AddMessageToTxFifoQ(h, &tx, (uint8_t *)data) == HAL_OK) {
            return true;
        }
    }

    return false;
}

/**
 * @brief 从指定总线取一帧（非阻塞）。
 * @param bus   目标总线
 * @param frame 输出：帧 ID、长度、数据
 * @retval true = 取到一帧；false = 队列为空或参数非法
 */
bool can_receive(can_bus_t bus, can_frame_t *frame)
{
    FDCAN_HandleTypeDef *h = can_handle(bus);
    FDCAN_RxHeaderTypeDef rx;

    if ((bus >= CAN_BUS_COUNT) || (frame == 0)) {
        return false;
    }

    if (HAL_FDCAN_GetRxFifoFillLevel(h, FDCAN_RX_FIFO0) == 0u) {
        return false;
    }

    if (HAL_FDCAN_GetRxMessage(h, FDCAN_RX_FIFO0, &rx, frame->data) != HAL_OK) {
        return false;
    }

    frame->id = rx.Identifier;
    frame->len = (uint8_t)rx.DataLength;

    return true;
}

/**
 * @brief 读指定总线的发送错误计数（TEC）。
 * @param bus 目标总线
 * @retval 0..255，每次"发出去没人 ACK"会增加 8
 *
 * 用途：判断总线上到底有没有活节点。
 * 一直为 0 说明对端正常应答；持续上涨说明没接电机 / 电机没电 / 线断。
 */
uint8_t can_tx_error_count(can_bus_t bus)
{
    FDCAN_HandleTypeDef *h = can_handle(bus);

    if (bus >= CAN_BUS_COUNT) {
        return 0u;
    }

    /* ECR: TEC[7:0] 发送错误计数，REC[14:8] 接收错误计数 */
    return (uint8_t)(h->Instance->ECR & 0xFFu);
}
