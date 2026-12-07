/**
 * @file  telemetry.c
 * @brief 上位机数据帧（只依赖 bsp/uart）
 *
 * 不用 snprintf("%f")：newlib-nano 默认没开浮点打印，要额外链接 _printf_float，
 * 体积大且慢。这里自己把 float 拆成"整数 + 3 位小数"，几百字节搞定。
 */
#include "telemetry.h"

#include <stdbool.h>
#include <stdarg.h>
#include <string.h>

#include "joint.h"
#include "uart.h"

#define TELEMETRY_DEC_SCALE  1000u
#define TELEMETRY_CH_BYTES   12u
#define TELEMETRY_TEXT_BYTES (TELEMETRY_MAX_CHANNELS * TELEMETRY_CH_BYTES + 2u)

/**
 * @brief 无符号整数转十进制字符串。
 * @param dst 输出缓冲（调用方保证足够大）
 * @param v   要转换的值
 * @retval 写入的字符数
 */
static uint32_t Telemetry_U32ToStr(char *dst, uint32_t v)
{
    char tmp[10];
    uint32_t k = 0u;

    if (v == 0u) {
        dst[0] = '0';
        return 1u;
    }

    while (v > 0u) {
        tmp[k++] = (char)('0' + (v % 10u));
        v /= 10u;
    }

    for (uint32_t i = 0u; i < k; i++) {
        dst[i] = tmp[k - 1u - i];
    }

    return k;
}

/**
 * @brief 浮点转"整数 + 3 位小数"字符串。
 * @param dst 输出缓冲
 * @param v   要转换的值
 * @retval 写入的字符数
 * @note  四舍五入到 3 位；-0.0004 这类会输出 0.000 而不是 -0.000。
 */
static uint32_t Telemetry_F32ToStr(char *dst, float v)
{
    uint32_t n = 0u;
    uint32_t ip;
    uint32_t frac;
    bool neg = false;

    /* 四舍五入后若为 0，就不打负号（避免出现 -0.000） */
    if (v < 0.0f) {
        neg = true;
        v = -v;
    }

    ip = (uint32_t)v;
    frac = (uint32_t)((v - (float)ip) * (float)TELEMETRY_DEC_SCALE + 0.5f);

    if (frac >= TELEMETRY_DEC_SCALE) {
        frac -= TELEMETRY_DEC_SCALE;
        ip += 1u;
    }

    if (neg && ((ip != 0u) || (frac != 0u))) {
        dst[n++] = '-';
    }

    n += Telemetry_U32ToStr(&dst[n], ip);

    dst[n++] = '.';
    dst[n++] = (char)('0' + ((frac / 100u) % 10u));
    dst[n++] = (char)('0' + ((frac / 10u) % 10u));
    dst[n++] = (char)('0' + (frac % 10u));

    return n;
}

/**
 * @brief 以文本 CSV 形式发送 n 个通道（走 DMA，不阻塞调用者）。
 * @param values 通道数组
 * @param count  1..TELEMETRY_MAX_CHANNELS
 * @note  输出形如 "1.234,5.678,-0.012\n"；若上一帧还在 DMA 发送中，
 *        本帧直接丢弃——100 Hz 下丢一帧不影响观察。
 */
void Telemetry_SendCsv(const float *values, uint8_t count)
{
    char buf[TELEMETRY_TEXT_BYTES];
    uint32_t k = 0u;

    if ((values == 0) || (count == 0u) || (count > TELEMETRY_MAX_CHANNELS)) {
        return;
    }

    for (uint8_t i = 0u; i < count; i++) {
        if (i != 0u) {
            buf[k++] = ',';
        }
        k += Telemetry_F32ToStr(&buf[k], values[i]);
    }

    buf[k++] = '\n';

    (void)uart_send_dma((const uint8_t *)buf, (uint16_t)k);
}

/**
 * @brief 以二进制定长帧形式发送 n 个通道。
 * @param values 通道数组
 * @param count  1..TELEMETRY_MAX_CHANNELS
 * @note  帧格式：n × float(小端) + 00 00 80 7F，共 4n+4 字节；
 *        上位机的通道数必须和 count 一致。
 */
void Telemetry_SendBinary(const float *values, uint8_t count)
{
    uint8_t buf[TELEMETRY_MAX_CHANNELS * 4u + 4u];
    uint16_t len;

    if ((values == 0) || (count == 0u) || (count > TELEMETRY_MAX_CHANNELS)) {
        return;
    }

    /* Cortex-M 是小端，float 直接按内存布局发出去 */
    (void)memcpy(buf, values, (size_t)count * 4u);
    len = (uint16_t)(count * 4u);

    buf[len++] = 0x00u;
    buf[len++] = 0x00u;
    buf[len++] = 0x80u;
    buf[len++] = 0x7Fu;

    (void)uart_send(buf, len);
}

/**
 * @brief 发送一行纯文本（状态/日志），自动补 '\n'。
 * @param text 字符串，不可为 0
 */
void Telemetry_Print(const char *text)
{
    if (text == 0) {
        return;
    }

    (void)uart_send_str(text);
    (void)uart_send((const uint8_t *)"\n", 1u);
}

/* ============================================================
 *  关节信息上报
 * ============================================================ */

/** 多关节打包用的静态缓冲（不能放栈上：uart_send_dma 是异步的） */
static char s_multi_buf[TELEMETRY_MULTI_BYTES];

/** 把 C 字符串拼到 dst 尾部，返回写入字符数 */
static uint32_t Telemetry_AppendStr(char *dst, const char *s)
{
    uint32_t n = 0u;

    while (s[n] != '\0') {
        dst[n] = s[n];
        n++;
    }

    return n;
}

/** 把一个 float 按小端写进 dst，返回写入字节数 */
static uint32_t Telemetry_PutF32(uint8_t *dst, float v)
{
    union {
        float f;
        uint32_t u;
    } c;

    c.f = v;
    dst[0] = (uint8_t)(c.u & 0xFFu);
    dst[1] = (uint8_t)((c.u >> 8) & 0xFFu);
    dst[2] = (uint8_t)((c.u >> 16) & 0xFFu);
    dst[3] = (uint8_t)((c.u >> 24) & 0xFFu);

    return 4u;
}

/**
 * @brief 拼一行文本："J3 pos=1.234 vel=..."（不含换行）。
 */
static uint32_t Telemetry_BuildJointText(char *buf, uint8_t j, const joint_t *jt, uint32_t fields)
{
    uint32_t n = 0u;

    buf[n++] = 'J';
    n += Telemetry_U32ToStr(&buf[n], (uint32_t)j + 1u);

    if ((fields & (uint32_t)JOINT_INFO_POS) != 0u) {
        n += Telemetry_AppendStr(&buf[n], " pos=");
        n += Telemetry_F32ToStr(&buf[n], jt->pos);
    }
    if ((fields & (uint32_t)JOINT_INFO_VEL) != 0u) {
        n += Telemetry_AppendStr(&buf[n], " vel=");
        n += Telemetry_F32ToStr(&buf[n], jt->pos_vel);
    }
    if ((fields & (uint32_t)JOINT_INFO_TOR) != 0u) {
        n += Telemetry_AppendStr(&buf[n], " tor=");
        n += Telemetry_F32ToStr(&buf[n], jt->pos_tor);
    }
    if ((fields & (uint32_t)JOINT_INFO_TARGET) != 0u) {
        n += Telemetry_AppendStr(&buf[n], " trg=");
        n += Telemetry_F32ToStr(&buf[n], jt->target);
    }
    if ((fields & (uint32_t)JOINT_INFO_FAULT) != 0u) {
        n += Telemetry_AppendStr(&buf[n], " fault=");
        n += Telemetry_U32ToStr(&buf[n], (uint32_t)jt->fault);
    }
    if ((fields & (uint32_t)JOINT_INFO_ONLINE) != 0u) {
        n += Telemetry_AppendStr(&buf[n], " on=");
        n += Telemetry_U32ToStr(&buf[n], (uint32_t)jt->online);
    }

    return n;
}

/**
 * @brief 拼一段纯数值 CSV（不含逗号分隔符、不含换行）。
 */
static uint32_t Telemetry_BuildJointCsv(char *buf, const joint_t *jt, uint32_t fields)
{
    uint32_t n = 0u;

    if ((fields & (uint32_t)JOINT_INFO_POS) != 0u) {
        n += Telemetry_F32ToStr(&buf[n], jt->pos);
    }
    if ((fields & (uint32_t)JOINT_INFO_VEL) != 0u) {
        if (n > 0u) { buf[n++] = ','; }
        n += Telemetry_F32ToStr(&buf[n], jt->pos_vel);
    }
    if ((fields & (uint32_t)JOINT_INFO_TOR) != 0u) {
        if (n > 0u) { buf[n++] = ','; }
        n += Telemetry_F32ToStr(&buf[n], jt->pos_tor);
    }
    if ((fields & (uint32_t)JOINT_INFO_TARGET) != 0u) {
        if (n > 0u) { buf[n++] = ','; }
        n += Telemetry_F32ToStr(&buf[n], jt->target);
    }
    if ((fields & (uint32_t)JOINT_INFO_FAULT) != 0u) {
        if (n > 0u) { buf[n++] = ','; }
        n += Telemetry_U32ToStr(&buf[n], (uint32_t)jt->fault);
    }
    if ((fields & (uint32_t)JOINT_INFO_ONLINE) != 0u) {
        if (n > 0u) { buf[n++] = ','; }
        n += Telemetry_U32ToStr(&buf[n], (uint32_t)jt->online);
    }

    return n;
}

/**
 * @brief 把变参里的关节号收集到 list，顺便校验。
 * @param count 个数
 * @param ap    变参列表
 * @param list  输出数组（长度 >= count）
 * @retval 有效个数，0 = 参数非法
 */
static uint8_t Telemetry_CollectJoints(uint8_t count, va_list *ap, uint8_t *list)
{
    if ((count == 0u) || (count > TELEMETRY_JOINTS_MAX)) {
        return 0u;
    }

    for (uint8_t i = 0u; i < count; i++) {
        const int v = va_arg(*ap, int);

        if ((v < 0) || (Joint_Get((uint8_t)v) == NULL)) {
            return 0u;
        }

        list[i] = (uint8_t)v;
    }

    return count;
}

/**
 * @brief 发送一个或多个关节（文本，每关节一行）。
 */
bool Telemetry_SendJoint(uint8_t count, uint32_t fields, ...)
{
    uint8_t list[TELEMETRY_JOINTS_MAX];
    va_list ap;
    uint32_t n = 0u;

    va_start(ap, fields);
    count = Telemetry_CollectJoints(count, &ap, list);
    va_end(ap);

    if (count == 0u) {
        return false;
    }

    for (uint8_t i = 0u; i < count; i++) {
        const joint_t *jt = Joint_Get(list[i]);
        char one[TELEMETRY_JOINT_BYTES];
        const uint32_t m = Telemetry_BuildJointText(one, list[i], jt, fields);

        if ((n + m + 1u) >= TELEMETRY_MULTI_BYTES) {
            break;
        }

        for (uint32_t k = 0u; k < m; k++) {
            s_multi_buf[n++] = one[k];
        }
        s_multi_buf[n++] = '\n';
    }

    return uart_send_dma((const uint8_t *)s_multi_buf, (uint16_t)n);
}

/**
 * @brief 发送一个或多个关节（纯数值 CSV，所有关节拼一行）。
 */
bool Telemetry_SendJointCsv(uint8_t count, uint32_t fields, ...)
{
    uint8_t list[TELEMETRY_JOINTS_MAX];
    va_list ap;
    uint32_t n = 0u;
    bool first = true;

    va_start(ap, fields);
    count = Telemetry_CollectJoints(count, &ap, list);
    va_end(ap);

    if (count == 0u) {
        return false;
    }

    for (uint8_t i = 0u; i < count; i++) {
        const joint_t *jt = Joint_Get(list[i]);
        char one[TELEMETRY_JOINT_BYTES];
        const uint32_t m = Telemetry_BuildJointCsv(one, jt, fields);

        if (!first && (n < (TELEMETRY_MULTI_BYTES - 2u))) {
            s_multi_buf[n++] = ',';
        }
        first = false;

        for (uint32_t k = 0u; k < m; k++) {
            if (n >= (TELEMETRY_MULTI_BYTES - 2u)) {
                break;
            }
            s_multi_buf[n++] = one[k];
        }
    }

    s_multi_buf[n++] = '\n';

    return uart_send_dma((const uint8_t *)s_multi_buf, (uint16_t)n);
}

/**
 * @brief 发送一个或多个关节（二进制，float32 小端 + VOFA 帧尾）。
 */
bool Telemetry_SendJointBinary(uint8_t count, uint32_t fields, ...)
{
    uint8_t list[TELEMETRY_JOINTS_MAX];
    va_list ap;
    uint32_t n = 0u;

    va_start(ap, fields);
    count = Telemetry_CollectJoints(count, &ap, list);
    va_end(ap);

    if (count == 0u) {
        return false;
    }

    for (uint8_t i = 0u; i < count; i++) {
        const joint_t *jt = Joint_Get(list[i]);

        if ((n + 28u) >= TELEMETRY_MULTI_BYTES) {
            break;
        }

        if ((fields & (uint32_t)JOINT_INFO_POS) != 0u) {
            n += Telemetry_PutF32((uint8_t *)&s_multi_buf[n], jt->pos);
        }
        if ((fields & (uint32_t)JOINT_INFO_VEL) != 0u) {
            n += Telemetry_PutF32((uint8_t *)&s_multi_buf[n], jt->pos_vel);
        }
        if ((fields & (uint32_t)JOINT_INFO_TOR) != 0u) {
            n += Telemetry_PutF32((uint8_t *)&s_multi_buf[n], jt->pos_tor);
        }
        if ((fields & (uint32_t)JOINT_INFO_TARGET) != 0u) {
            n += Telemetry_PutF32((uint8_t *)&s_multi_buf[n], jt->target);
        }
        if ((fields & (uint32_t)JOINT_INFO_FAULT) != 0u) {
            n += Telemetry_PutF32((uint8_t *)&s_multi_buf[n], (float)jt->fault);
        }
        if ((fields & (uint32_t)JOINT_INFO_ONLINE) != 0u) {
            n += Telemetry_PutF32((uint8_t *)&s_multi_buf[n], (float)jt->online);
        }
    }

    s_multi_buf[n++] = 0x00;
    s_multi_buf[n++] = 0x00;
    s_multi_buf[n++] = 0x80;
    s_multi_buf[n++] = 0x7F;

    return uart_send_dma((const uint8_t *)s_multi_buf, (uint16_t)n);
}
