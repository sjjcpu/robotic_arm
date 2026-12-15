/**
 * @file  uart.c
 * @brief USART1 字节级发送（PA9=TX / PA10=RX，115200-8N1，TX 走 DMA）
 *
 * 提供两种发送方式：
 *   阻塞  uart_send / uart_send_str   —— 短数据、初始化打印
 *   DMA   uart_send_dma               —— 周期遥测，不占用调用者时间
 *
 * DMA 通道由 CubeMX 生成：DMA1_Stream0 + DMA_REQUEST_USART1_TX，
 * 在 HAL_UART_MspInit 里通过 __HAL_LINKDMA 挂到 huart1.hdmatx。
 */
#include "uart.h"

#include <string.h>

#include "usart.h"

/**
 * DMA 发送缓冲：必须静态、且必须放在 DMA 能访问的 RAM 里。
 * STM32H7 的 DMA1 属于 D2 域，访问不到 DTCM（默认的 .bss 所在），
 * 所以用链接脚本里的 .dma_buffer 段（映射到 RAM_D2，0x30000000）。
 */
static uint8_t s_dma_buf[UART_DMA_BUF_SIZE]
    __attribute__((section(".dma_buffer"), aligned(32)));

/** DMA 忙标志：true 表示上一帧还在发送 */
static volatile bool s_dma_busy = false;

/** 完成的 DMA 帧计数（调试用） */
static volatile uint32_t s_dma_count = 0u;

bool uart_send(const uint8_t *data, uint16_t len)
{
    if ((data == 0) || (len == 0u)) {
        return false;
    }

    return (HAL_UART_Transmit(&huart1, (uint8_t *)data, len, UART_TIMEOUT_MS) == HAL_OK);
}

bool uart_send_str(const char *text)
{
    if (text == 0) {
        return false;
    }

    return uart_send((const uint8_t *)text, (uint16_t)strlen(text));
}

bool uart_send_dma(const uint8_t *data, uint16_t len)
{
    if ((data == 0) || (len == 0u) || (len > UART_DMA_BUF_SIZE)) {
        return false;
    }

    /* 上一帧还没发完，直接放弃这一帧（遥测不需要补发） */
    if (s_dma_busy) {
        return false;
    }

    /* 拷贝到静态缓冲：HAL_UART_Transmit_DMA 是异步的，源缓冲不能是栈变量 */
    (void)memcpy(s_dma_buf, data, len);

    s_dma_busy = true; /* 先置位，避免启动瞬间中断回调把标志清掉 */

    if (HAL_UART_Transmit_DMA(&huart1, s_dma_buf, len) != HAL_OK) {
        s_dma_busy = false;
        return false;
    }

    return true;
}

bool uart_dma_busy(void)
{
    return s_dma_busy;
}

uint32_t uart_dma_tx_count(void)
{
    return s_dma_count;
}

/**
 * @brief 发送完成回调（HAL 弱函数重定义）。
 * @param huart 触发中断的串口句柄
 */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) {
        s_dma_busy = false;
        s_dma_count++;
    }
}

/* ============================================================
 *  接收：中断逐字节收 → 环形缓冲
 * ============================================================ */

/** 当前接收字节的落点 */
static uint8_t s_rx_byte;

/** 环形缓冲 */
static uint8_t s_rx_buf[UART_RX_BUF_SIZE];

/** 写指针（中断里改） */
static volatile uint16_t s_rx_head = 0u;

/** 读指针（任务里改） */
static volatile uint16_t s_rx_tail = 0u;

/** 因为缓冲满而丢掉的字节数（调试用） */
static volatile uint32_t s_rx_overflow = 0u;

void uart_rx_start(void)
{
    s_rx_head = 0u;
    s_rx_tail = 0u;
    s_rx_overflow = 0u;
    (void)HAL_UART_Receive_IT(&huart1, &s_rx_byte, 1u);
}

uint16_t uart_rx_read(uint8_t *dst, uint16_t max)
{
    uint16_t n = 0u;

    if (dst == NULL) {
        return 0u;
    }

    while ((n < max) && (s_rx_tail != s_rx_head)) {
        dst[n] = s_rx_buf[s_rx_tail];
        s_rx_tail = (uint16_t)((s_rx_tail + 1u) % UART_RX_BUF_SIZE);
        n++;
    }

    return n;
}

/**
 * @brief 接收完成回调：收 1 字节 → 入环形缓冲 → 重新挂接收。
 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance != USART1) {
        return;
    }

    {
        const uint16_t next = (uint16_t)((s_rx_head + 1u) % UART_RX_BUF_SIZE);

        if (next != s_rx_tail) {
            s_rx_buf[s_rx_head] = s_rx_byte;
            s_rx_head = next;
        } else {
            s_rx_overflow++;
        }
    }

    (void)HAL_UART_Receive_IT(&huart1, &s_rx_byte, 1u);
}

/**
 * @brief 串口错误回调：清错误并重新挂接收，避免一次溢出就永久收不到。
 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1) {
        s_rx_overflow++;
        __HAL_UART_CLEAR_OREFLAG(huart);
        (void)HAL_UART_Receive_IT(&huart1, &s_rx_byte, 1u);
    }
}
uint32_t uart_rx_errors(void) { return s_rx_overflow; }
