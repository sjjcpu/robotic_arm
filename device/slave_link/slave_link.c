/**
 * @file  slave_link.c
 * @brief 从臂：位置同步帧接收与解析
 *
 * 逐字节状态机：找帧头 → 收满 21 字节 → 校验版本/关节数/CRC → 更新目标。
 */
#include "slave_link.h"

#include <stddef.h>

#include "uart.h"

static float s_pos[SLAVE_LINK_MAX_JOINTS];
static uint8_t s_count = 0u;
static uint32_t s_last_ms = 0u;
static uint32_t s_frames = 0u;
static uint32_t s_errors = 0u;
static uint8_t s_seq;
static bool s_ever_rx = false;

/** 解析缓冲 */
static uint8_t s_buf[SLAVE_LINK_FRAME_LEN];
static uint8_t s_len = 0u;
static uint8_t s_state = 0u; /* 0=找 A5，1=找 5A，2=收整帧 */

/**
 * @brief CRC16-CCITT（多项式 0x1021，初值 0xFFFF）。
 */
uint16_t SlaveLink_Crc16(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFFu;

    for (uint16_t i = 0u; i < len; i++) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);

        for (uint8_t b = 0u; b < 8u; b++) {
            if ((crc & 0x8000u) != 0u) {
                crc = (uint16_t)((uint16_t)(crc << 1) ^ 0x1021u);
            } else {
                crc = (uint16_t)(crc << 1);
            }
        }
    }

    return crc;
}

/**
 * @brief 校验并应用一帧。
 */
static void SlaveLink_HandleFrame(uint32_t now_ms)
{
    const uint8_t n = s_buf[3];
    uint16_t crc_rx;
    uint16_t crc_calc;

    if ((s_buf[2] != SLAVE_LINK_VERSION) || (n != SLAVE_LINK_MAX_JOINTS)) {
        s_errors++;
        return;
    }

    crc_rx = (uint16_t)((uint16_t)s_buf[19] | ((uint16_t)s_buf[20] << 8));
    crc_calc = SlaveLink_Crc16(&s_buf[2], (uint16_t)(SLAVE_LINK_FRAME_LEN - 4u));

    if (crc_rx != crc_calc) {
        s_errors++;
        return;
    }

    const uint8_t delta = (uint8_t)(s_buf[4] - s_seq);
    if ((s_ever_rx && delta == 0u) || (SlaveLink_IsAlive(now_ms) && delta >= 128u)) {
        s_errors++;
        return;
    }
    s_seq = s_buf[4];
    for (uint8_t j = 0u; j < n; j++) {
        const int16_t raw = (int16_t)((uint16_t)s_buf[5u + (2u * j)] |
                                      ((uint16_t)s_buf[6u + (2u * j)] << 8));
        s_pos[j] = (float)raw * SLAVE_LINK_POS_SCALE;
    }

    s_count = n;
    s_last_ms = now_ms;
    s_ever_rx = true;
    s_frames++;
}

void SlaveLink_Init(void)
{
    s_count = 0u;
    s_len = 0u;
    s_state = 0u;
    s_frames = 0u;
    s_errors = 0u;
    s_ever_rx = false;

    for (uint8_t j = 0u; j < SLAVE_LINK_MAX_JOINTS; j++) {
        s_pos[j] = 0.0f;
    }

    uart_rx_start();
}

void SlaveLink_ResetParser(void) { s_state = 0; s_len = 0; }

void SlaveLink_Feed(uint8_t b, uint32_t now_ms)
{
    switch (s_state) {
    case 0u:
        if (b == SLAVE_LINK_HEAD0) {
            s_buf[0] = b;
            s_state = 1u;
        }
        break;

    case 1u:
        if (b == SLAVE_LINK_HEAD1) {
            s_buf[1] = b;
            s_len = 2u;
            s_state = 2u;
        } else if (b == SLAVE_LINK_HEAD0) {
            s_state = 1u; /* 连续两个 A5，重新等 5A */
        } else {
            s_state = 0u;
        }
        break;

    default:
        s_buf[s_len] = b;
        s_len++;

        if (s_len >= SLAVE_LINK_FRAME_LEN) {
            SlaveLink_HandleFrame(now_ms);
            s_len = 0u;
            s_state = 0u;
        }
        break;
    }
}

void SlaveLink_Poll(uint32_t now_ms)
{
    uint8_t chunk[32];
    const uint16_t n = uart_rx_read(chunk, (uint16_t)sizeof(chunk));

    for (uint16_t i = 0u; i < n; i++) {
        SlaveLink_Feed(chunk[i], now_ms);
    }
}

bool SlaveLink_IsAlive(uint32_t now_ms)
{
    if (!s_ever_rx) {
        return false;
    }

    return (uint32_t)(now_ms - s_last_ms) <= SLAVE_LINK_TIMEOUT_MS;
}

uint8_t SlaveLink_GetPositions(float *q, uint8_t max)
{
    uint8_t n = s_count;

    if ((q == NULL) || (n == 0u)) {
        return 0u;
    }

    if (n > max) {
        n = max;
    }

    for (uint8_t j = 0u; j < n; j++) {
        q[j] = s_pos[j];
    }

    return n;
}

uint32_t SlaveLink_GetFrameCount(void)
{
    return s_frames;
}

uint32_t SlaveLink_GetErrorCount(void)
{
    return s_errors;
}
