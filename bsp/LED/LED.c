/**
 * @file  LED.c
 * @brief 板载 WS2812 彩灯（SPI6_MOSI / PA7）
 *
 * 编码规则（器件用高电平宽度区分 0/1）：
 *   每个 LED 位 = 3 个 SPI 位：0 -> 100，1 -> 110
 *   一帧 = 24 bit（G7..G0 R7..R0 B7..B0，高位在前）x 3 = 72 bit = 9 字节
 *
 * 复位：器件要求数据线低电平 > 50 us 才认为一帧开始/结束。
 *   帧前补 LED_RESET_BYTES 个 0x00 字节（数据线保持低），
 *   整段一次性交给 SPI，中间不留空隙。
 */
#include "LED.h"

#include <stdbool.h>
#include <string.h>

#include "main.h"
#include "spi.h"

#define LED_FRAME_BYTES 9u
#define LED_BUF_BYTES   (LED_RESET_BYTES + LED_FRAME_BYTES)

static bool s_ready = false;

/**
 * @brief 把 24 位 GRB 颜色编码成 9 字节 SPI 波形。
 * @param out 输出缓冲区，长度 9 字节
 * @param g   绿色分量 0..255
 * @param r   红色分量 0..255
 * @param b   蓝色分量 0..255
 * @note  每个灯位用 3 个 SPI 位表示：0 -> 100，1 -> 110，高位在前。
 */
static void LED_encode(uint8_t out[LED_FRAME_BYTES], uint8_t g, uint8_t r, uint8_t b)
{
    const uint32_t grb = ((uint32_t)g << 16) | ((uint32_t)r << 8) | (uint32_t)b;
    int bit = 0;

    (void)memset(out, 0, LED_FRAME_BYTES);

    for (int i = 23; i >= 0; i--) {
        const int one = (int)((grb >> (uint32_t)i) & 1u);

        /* 3 个 SPI 位：1 -> 110，0 -> 100 */
        for (int k = 0; k < 3; k++) {
            const int level = (k == 0) ? 1 : ((k == 1) ? one : 0);

            if (level != 0) {
                out[bit >> 3] |= (uint8_t)(0x80u >> (bit & 7));
            }
            bit++;
        }
    }
}

/**
 * @brief 初始化板载指示灯，并设为熄灭。
 * @note  可重复调用，第二次起直接返回。
 */
void LED_init(void)
{
    if (s_ready) {
        return;
    }

    s_ready = true;
    LED_off(); /* 上电即给一个确定状态：灭 */
}

/**
 * @brief 设置指示灯颜色。
 * @param r 红色 0..255
 * @param g 绿色 0..255
 * @param b 蓝色 0..255
 * @note  参数按 RGB 顺序书写，内部会换成灯珠要求的 GRB 顺序；
 *        帧前会先补 LED_RESET_BYTES 个 0x00 产生复位低电平。
 */
void LED_set_color(uint8_t r, uint8_t g, uint8_t b)
{
    uint8_t buf[LED_BUF_BYTES];

    if (!s_ready) {
        LED_init();
    }

    /* 前导复位：全 0 字节在数据线上就是持续低电平 */
    (void)memset(buf, 0, LED_RESET_BYTES);
    LED_encode(&buf[LED_RESET_BYTES], g, r, b);

    (void)HAL_SPI_Transmit(&hspi6, buf, (uint16_t)LED_BUF_BYTES, 20u);
}

/**
 * @brief 熄灭指示灯，等价于 LED_set_color(0, 0, 0)。
 */
void LED_off(void)
{
    LED_set_color(0u, 0u, 0u);
}
