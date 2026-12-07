/**
 * @file  serial_cmd.c
 * @brief 串口文本命令解析 + 状态回传（供网页界面使用）
 *
 * 实现要点：
 *   · 只认可见 ASCII（0x20~0x7E）+ 换行，二进制字节直接丢弃
 *   · 命令在 SerialCmd_Poll 里执行，避免在中断/读缓冲上下文里动电机
 *   · 状态行用 sprintf 拼好后走 uart_send_dma，不阻塞
 */
#include "serial_cmd.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "joint.h"
#include "main.h"
#include "uart.h"

/**
 * 界面目标 → 关节目标 的换算表。
 *
 *   q_joint = K_JOG_SIGN[j] × K_JOG_SCALE[j] × q_ui + K_JOG_OFFSET[j]
 *
 * 用途：
 *   · 方向反了   → K_JOG_SIGN 改 -1
 *   · 幅度过大   → K_JOG_SCALE 改小（例如 0.5 表示实际只转一半）
 *   · 有零点偏移 → K_JOG_OFFSET
 *
 * 注意：只影响**界面手动模式**，不影响主臂跟随。
 */
static const float K_JOG_SIGN[8] = {
    +1.0f, +1.0f, +1.0f, -1.0f, +1.0f, +1.0f, +1.0f, +1.0f,
};
/*          J1     J2     J3     J4↑    J5     J6     J7     EE
 *  J4 内部取反：界面 0~3.14  →  关节 0~-3.14 */
/*          J1     J2     J3     J4↑    J5     J6     J7     EE */

static const float K_JOG_SCALE[8] = {
    1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f,
};
/*          J1    J2    J3    J4    J5↑   J6    J7    EE */

static const float K_JOG_OFFSET[8] = {
    0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
};

/* ============================================================
 *  重力自标定采样缓冲（方案 B）
 *
 *  用法：手臂摆到某姿态、静止后发一次 "C"，固件把当前
 *        8 个角度 + 8 个力矩存进这里。采 6~16 组后用调试器
 *        一次性读出来做最小二乘拟合。
 *
 *  原理：MIT 模式下稳态输出力矩 = 重力负载，所以 tor 就是
 *        该姿态下的重力力矩。
 * ============================================================ */

#define CAL_MAX_SAMPLES 16u

/** 采到的样本数 */
volatile uint32_t g_cal_n = 0u;

/** 每个样本的角度（rad） */
volatile float g_cal_pos[CAL_MAX_SAMPLES][SERIAL_CMD_MAX_JOINTS];

/** 每个样本的速度（rad/s），用来判断"采的时候是不是还在动" */
volatile float g_cal_vel[CAL_MAX_SAMPLES][SERIAL_CMD_MAX_JOINTS];

/** 每个样本的力矩（N·m） */
volatile float g_cal_tor[CAL_MAX_SAMPLES][SERIAL_CMD_MAX_JOINTS];

/* ---- 采样平滑：按下 C 后连续读 100 ms 取平均，抑制噪声 ---- */
#define CAL_COLLECT_MS   100u
#define CAL_COLLECT_STEP 5u

static uint32_t s_cal_t0 = 0u;
static uint16_t s_cal_n = 0u;
static float s_cal_sum_pos[8];
static float s_cal_sum_tor[8];

/** 一行的缓冲 */
static char s_line[SERIAL_CMD_LINE_MAX];

/** 当前行长 */
static uint16_t s_len = 0u;

/** 行满了但还没换行 → 丢弃整行 */
static bool s_overflow = false;

/** 有完整命令行待执行 */
static volatile bool s_has_cmd = false;

/** 已完成的命令行（从 s_line 拷贝过来） */
static char s_cmd[SERIAL_CMD_LINE_MAX];

/** 运行模式 */
static uint8_t s_mode = SERIAL_CMD_MODE_FOLLOW;

/** 状态流开关 */
static bool s_stream = true;

/** 状态行周期（毫秒），示教时可以调快到 20 ms */
static uint16_t s_status_ms = SERIAL_CMD_STATUS_PERIOD_MS;

/** 重力前馈开关（默认关：先纯位置环） */
static bool s_ff_enabled = false;

/** 重力补偿力度系数（1.0 = 按拟合值，可加大） */
static float s_ff_scale = 1.0f;

/** 学习到的补偿修正量（各关节），叠加在模型输出上 */
static float s_ff_trim[8] = {0};

/** 回放期间临时开启重力补偿（P 命令），正常手动不补偿 */
static bool s_play_ff = false;

/** 目标角（手动模式用） */
static float s_target[SERIAL_CMD_MAX_JOINTS];

/** 位置增益 */
static float s_kp = 100.0f;
static float s_kd = 1.5f;

/** 下次发状态的时刻 */
static uint32_t s_next_status_ms = 0u;

/**
 * @brief 把 "1.23" 之类的字符串转 float。
 */
static bool parse_float(const char *s, float *out)
{
    char *end = NULL;
    const float v = strtof(s, &end);

    if (end == s) {
        return false;
    }

    *out = v;

    return true;
}

/**
 * @brief 切分一行成若干 token。
 * @retval token 个数
 */
static uint8_t split(char *line, char **tok, uint8_t max)
{
    uint8_t n = 0u;
    char *p = line;

    while ((*p != '\0') && (n < max)) {
        while ((*p == ' ') || (*p == '\t') || (*p == ',')) {
            p++;
        }
        if (*p == '\0') {
            break;
        }
        tok[n] = p;
        n++;
        while ((*p != '\0') && (*p != ' ') && (*p != '\t') && (*p != ',')) {
            p++;
        }
        if (*p != '\0') {
            *p = '\0';
            p++;
        }
    }

    return n;
}

/**
 * @brief 发送状态行。
 */
static void send_status(uint32_t now_ms)
{
    char out[80];
    int n;
    uint8_t i;
    uint32_t mask = 0u;

    /* 每拍只发一行：一次 DMA 传输约 3 ms，连发三行会被 s_dma_busy 丢掉后两行。
     * 用 5 拍一个循环：S, Q, Q, Q, R —— 即 Q 占 60%，S/R 各 20%。 */
    static uint8_t s_cycle = 0u;
    const uint8_t phase = (uint8_t)(s_cycle % 5u);
    s_cycle++;

    if (phase == 0u) {
        /* ① 模式 / 增益 / 在线数 / 在线位图 */
        for (i = 0u; i < SERIAL_CMD_MAX_JOINTS; i++) {
            if (Joint_IsOnline(i)) {
                mask |= (1u << i);
            }
        }
        n = snprintf(out, sizeof(out), "S,%c,%u,%u,%u,%04X,%d\n",
                     (s_mode == SERIAL_CMD_MODE_MANUAL) ? 'M' : ((s_mode == SERIAL_CMD_MODE_COMP) ? 'O' : 'F'),
                     (unsigned)(s_kp * 100.0f), (unsigned)(s_kd * 100.0f),
                     (unsigned)Joint_OnlineCount(), (unsigned)mask,
                 (int)(Joint_GetTor(3) * 100.0f));
    } else if (phase == 1u) {
        /* ③ 8 个力矩 */
        n = snprintf(out, sizeof(out), "R");
        for (i = 0u; (i < SERIAL_CMD_MAX_JOINTS) && (n > 0) && (n < (int)sizeof(out) - 10); i++) {
            n += snprintf(out + n, sizeof(out) - (size_t)n, ",%d", (int)(Joint_GetTor(i) * 100.0f));
        }
        if ((n > 0) && (n < (int)sizeof(out) - 2)) {
            out[n++] = '\n';
        }
    } else {
        /* ② 8 个实测角度 */
        n = snprintf(out, sizeof(out), "Q");
        for (i = 0u; (i < SERIAL_CMD_MAX_JOINTS) && (n > 0) && (n < (int)sizeof(out) - 10); i++) {
            n += snprintf(out + n, sizeof(out) - (size_t)n, ",%d", (int)(Joint_GetPos(i) * 100.0f));
        }
        if ((n > 0) && (n < (int)sizeof(out) - 2)) {
            out[n++] = '\n';
        }
    }

    if ((n > 0) && (n <= (int)sizeof(out))) {
        (void)uart_send_dma((const uint8_t *)out, (uint16_t)n);
    }

    s_next_status_ms = now_ms + s_status_ms;
}

/**
 * @brief 执行一条命令。
 */
static void handle_cmd(char *line, uint32_t now_ms)
{
    char *tok[12];
    const uint8_t nt = split(line, tok, 12u);
    const uint8_t cnt = Joint_GetCount();
    uint8_t i;

    if (nt == 0u) {
        return;
    }

    switch (tok[0][0]) {
    case 'M': /* 手动模式：目标对齐当前角度，并恢复位置刚度 */
        s_mode = SERIAL_CMD_MODE_MANUAL;
        for (i = 0u; (i < cnt) && (i < SERIAL_CMD_MAX_JOINTS); i++) {
            s_target[i] = Joint_GetPos(i);
            Joint_SetGain(i, (s_kp < 10.0f) ? 30.0f : s_kp, (s_kd < 0.2f) ? 1.0f : s_kd);
        }
        break;

    case 'F': /* 跟随模式：同样恢复刚度 */
        s_mode = SERIAL_CMD_MODE_FOLLOW;
        for (i = 0u; (i < cnt) && (i < SERIAL_CMD_MAX_JOINTS); i++) {
            Joint_SetGain(i, (s_kp < 10.0f) ? 30.0f : s_kp, (s_kd < 0.2f) ? 1.0f : s_kd);
        }
        break;

    case 'O': /* 补偿模式：只有重力补偿，kp=0，可手推 */
        s_mode = SERIAL_CMD_MODE_COMP;
        break;

    case 'E':
        /* 使能后恢复刚度 + 目标对齐当前位置（避免跳变） */
        for (i = 0u; (i < cnt) && (i < SERIAL_CMD_MAX_JOINTS); i++) {
            Joint_SetPos(i, Joint_GetPos(i));
            Joint_SetGain(i, (s_kp < 10.0f) ? 100.0f : s_kp, (s_kd < 0.2f) ? 1.5f : s_kd);
        }
        (void)Joint_EnableAll(now_ms);
        break;

    case 'D':
        Joint_DisableAll();
        break;

    case 'X': /* 释放 */
        for (i = 0u; i < cnt; i++) {
            Joint_Release(i);
        }
        s_mode = SERIAL_CMD_MODE_FOLLOW;
        break;

    case 'G':
        if (nt >= 3u) {
            float kp, kd;

            if (parse_float(tok[1], &kp) && parse_float(tok[2], &kd)) {
                s_kp = kp;
                s_kd = kd;
                for (i = 0u; i < cnt; i++) {
                    Joint_SetGain(i, s_kp, s_kd);
                }
            }
        }
        break;

    case 'J': /* J <i> <rad> */
        if (nt >= 3u) {
            float ang;
            const int idx = atoi(tok[1]);

            if (parse_float(tok[2], &ang) && (idx >= 1) && (idx <= (int)cnt)) {
                if ((idx - 1) < (int)SERIAL_CMD_MAX_JOINTS) {
                    s_target[idx - 1] = ang;
                }
            }
        }
        break;

    case 'A': /* A <r1> ... <rN> */
        for (i = 0u; (i + 1u) < nt; i++) {
            float ang;

            if (parse_float(tok[i + 1u], &ang) && (i < SERIAL_CMD_MAX_JOINTS)) {
                s_target[i] = ang;
            }
        }
        break;

    case 'Z': /* 置零：把当前位置记成零点 */
        (void)Joint_SetZeroAll();
        break;

    case 'C': /* 开始采集一个样本（内部做 100 ms 平均） */
        if ((g_cal_n < CAL_MAX_SAMPLES) && (s_cal_n == 0u)) {
            for (i = 0u; i < SERIAL_CMD_MAX_JOINTS; i++) {
                s_cal_sum_pos[i] = 0.0f;
                s_cal_sum_tor[i] = 0.0f;
            }
            s_cal_n = 1u;              /* 进入采集状态 */
            s_cal_t0 = now_ms;
        }
        break;

    case 'P': /* 回放补偿开关：P 1 = 开，P 0 = 关 */
        if (nt >= 2u) {
            s_play_ff = (atoi(tok[1]) != 0);
        }
        break;

    case 'U': /* 学习补偿：U 1 = 记录当前各关节实测力矩，U 0 = 清除 */
        if (nt >= 2u) {
            if (atoi(tok[1]) != 0) {
                for (i = 0u; (i < SERIAL_CMD_MAX_JOINTS); i++) {
                    s_ff_trim[i] = Joint_GetTor(i);   /* 浮空时实测力矩 ≈ 重力 */
                }
            } else {
                for (i = 0u; (i < SERIAL_CMD_MAX_JOINTS); i++) {
                    s_ff_trim[i] = 0.0f;
                }
            }
        }
        break;

    case 'N': /* 补偿力度：N <0.2..2.0> */
        if (nt >= 2u) {
            float v;
            if (parse_float(tok[1], &v) && (v >= 0.2f) && (v <= 2.0f)) {
                s_ff_scale = v;
            }
        }
        break;

    case 'W': /* 重力前馈开关 */
        if (nt >= 2u) {
            s_ff_enabled = (atoi(tok[1]) != 0);
        }
        break;

    case 'K': /* 清空采样 */
        g_cal_n = 0u;
        break;

    case 'B': /* 状态行周期：B <10..200 毫秒>（示教时调快）*/
        if (nt >= 2u) {
            const int ms = atoi(tok[1]);
            if ((ms >= 10) && (ms <= 200)) {
                s_status_ms = (uint16_t)ms;
            }
        }
        break;

    case 'T':
        if (nt >= 2u) {
            s_stream = (atoi(tok[1]) != 0);
        }
        break;

    case '?':
        send_status(now_ms);
        return;

    default:
        break;
    }
}

void SerialCmd_Init(void)
{
    const uint8_t cnt = Joint_GetCount();
    uint8_t i;

    s_len = 0u;
    s_overflow = false;
    s_has_cmd = false;
    s_mode = SERIAL_CMD_MODE_FOLLOW;
    s_stream = true;
    s_next_status_ms = 0u;

    for (i = 0u; i < SERIAL_CMD_MAX_JOINTS; i++) {
        s_target[i] = (i < cnt) ? Joint_GetPos(i) : 0.0f;
    }
}

void SerialCmd_Feed(uint8_t b)
{
    /* 只接受可见字符和换行 */
    if ((b == '\r') || (b == '\n')) {
        if ((s_len > 0u) && !s_overflow) {
            s_line[s_len] = '\0';
            memcpy(s_cmd, s_line, s_len + 1u);
            s_has_cmd = true;
        }
        s_len = 0u;
        s_overflow = false;
        return;
    }

    if ((b < 0x20u) || (b > 0x7Eu)) {
        return; /* 二进制帧的字节，忽略 */
    }

    if (s_len < (SERIAL_CMD_LINE_MAX - 1u)) {
        s_line[s_len] = (char)b;
        s_len++;
    } else {
        s_overflow = true;
    }
}

void SerialCmd_Poll(uint32_t now_ms)
{
    if (s_has_cmd) {
        s_has_cmd = false;
        handle_cmd(s_cmd, now_ms);
    }

    if (s_stream && ((int32_t)(now_ms - s_next_status_ms) >= 0)) {
        send_status(now_ms);
    }
}

uint8_t SerialCmd_GetMode(void)
{
    return s_mode;
}

bool SerialCmd_IsManual(void)
{
    return (s_mode == SERIAL_CMD_MODE_MANUAL);
}

uint8_t SerialCmd_GetTargets(float *q, uint8_t max)
{
    uint8_t n = Joint_GetCount();

    if ((q == NULL) || (n == 0u)) {
        return 0u;
    }

    if (n > max) {
        n = max;
    }

    if (n > SERIAL_CMD_MAX_JOINTS) {
        n = SERIAL_CMD_MAX_JOINTS;
    }

    for (uint8_t i = 0u; i < n; i++) {
        q[i] = (K_JOG_SIGN[i] * K_JOG_SCALE[i] * s_target[i]) + K_JOG_OFFSET[i];
    }

    return n;
}

float SerialCmd_GetKp(void)
{
    return s_kp;
}

float SerialCmd_GetKd(void)
{
    return s_kd;
}
bool SerialCmd_IsFfEnabled(void)
{
    return s_ff_enabled;
}

void SerialCmd_SyncTargets(void)
{
    for (uint8_t i = 0u; i < SERIAL_CMD_MAX_JOINTS; i++) {
        s_target[i] = Joint_GetPos(i);
    }
}

float SerialCmd_GetFfScale(void)
{
    return s_ff_scale;
}

float SerialCmd_GetFfTrim(uint8_t j)
{
    return (j < 8u) ? s_ff_trim[j] : 0.0f;
}

bool SerialCmd_IsPlayFf(void)
{
    return s_play_ff;
}

/**
 * @brief 采样平滑节拍：由电机任务 1 kHz 调用。
 *
 * 按下 C 后连续 100 ms 采样再取平均，抑制力矩读数的量化噪声。
 */
void SerialCmd_CalTick(uint32_t now_ms)
{
    if (s_cal_n == 0u) {
        return;
    }
    if ((now_ms - s_cal_t0) < CAL_COLLECT_STEP) {
        return;
    }
    s_cal_t0 = now_ms;

    for (uint8_t i = 0u; i < 8u; i++) {
        s_cal_sum_pos[i] += Joint_GetPos(i);
        s_cal_sum_tor[i] += Joint_GetTor(i);
    }
    s_cal_n++;

    /* 采满 CAL_COLLECT_MS / CAL_COLLECT_STEP 次 → 存平均 */
    if (s_cal_n > (CAL_COLLECT_MS / CAL_COLLECT_STEP)) {
        const float k = 1.0f / (float)(s_cal_n - 1u);

        if (g_cal_n < CAL_MAX_SAMPLES) {
            const uint32_t cn = g_cal_n;
            for (uint8_t i = 0u; i < 8u; i++) {
                g_cal_pos[cn][i] = s_cal_sum_pos[i] * k;
                g_cal_tor[cn][i] = s_cal_sum_tor[i] * k;
                g_cal_vel[cn][i] = 0.0f;
            }
            g_cal_n = cn + 1u;
        }
        s_cal_n = 0u;
    }
}
