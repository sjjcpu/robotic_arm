#ifndef DM_LED_H
#define DM_LED_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 板载 WS2812 彩灯（SPI6_MOSI / PA7）。
 *
 * 本板是 SPI 驱动单线灯珠：
 *   每个灯位用 3 个 SPI 位表示（0 -> 100，1 -> 110），
 *   一帧 = 24 bit(GRB) x 3 = 72 bit = 9 字节。
 *
 * ⚠ SPI6 = PCLK4 / 64 = 2.148 MHz，一个 0x00 字节 = 3.72 us，
 *   16 字节 = 59.5 us > 器件要求的 50 us 复位门限。
 *   改 SPI 分频或时钟源时，这个字节数要重算。
 */
#define LED_RESET_BYTES 16u

void LED_init(void);
void LED_set_color(uint8_t r, uint8_t g, uint8_t b);
void LED_off(void);

#ifdef __cplusplus
}
#endif

#endif /* DM_LED_H */
