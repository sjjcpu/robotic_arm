/* Single RX owner. Binary bytes never enter the framed command decoder. */
#include "serial_cmd.h"
#include "slave_link.h"
#include "arm_control.h"
#include "uart.h"
#include <math.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>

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
static float s_cal_sum_tor[8], s_cal_sum_vel[8];

/** 一行的缓冲 */
static char s_line[SERIAL_CMD_LINE_MAX];
static uint16_t s_len;
static uint8_t binary_left;
static bool text_active;
static uint32_t last_byte, errors;
static bool s_stream = true;
static uint16_t s_status_ms = SERIAL_CMD_STATUS_PERIOD_MS;
static uint32_t s_next_status_ms;

static bool parse_float(const char *s, float *out)
{
    char *end = NULL;
    const float v = strtof(s, &end);

    if (end == s || *end != '\0' || !isfinite(v)) {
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
    char out[128];
    const arm_status_t *a=Arm_Status();
    int n;
    uint8_t i;
    uint32_t mask = 0u;

    /* 每拍只发一行：一次 DMA 传输约 3 ms，连发三行会被 s_dma_busy 丢掉后两行。
     * 用 5 拍一个循环：S, R, Q, Q, Q —— 即 Q 占 60%，S/R 各 20%。 */
    static uint8_t s_cycle = 0u;
    const uint8_t phase = (uint8_t)(s_cycle % 5u);
    s_cycle++;

    if (phase == 0u) {
        /* Mode, applied J1 gains, enabled mask and protection state. */
        for (i = 0u; i < SERIAL_CMD_MAX_JOINTS; i++) {
            if (Joint_IsOnline(i)) {
                mask |= (1u << i);
            }
        }
        n = snprintf(out, sizeof(out), "S,%c,%u,%u,%u,%04X,%d,%u,%s,%u,%u,%02X\n",
                     a->mode, (unsigned)(Joint_Get(0)->kp*100), (unsigned)(Joint_Get(0)->kd*100),
                     (unsigned)Joint_OnlineCount(), (unsigned)mask, (int)(Joint_GetTor(3)*100),
                     (unsigned)a->state,a->reason,(unsigned)a->ff,(unsigned)a->play_ff,(unsigned)Arm_BadMask());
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

static void handle_cmd(char *line, uint32_t now)
{
    char *tok[12];
    uint8_t n=split(line,tok,12u);
    if (n==0 || tok[0][1]!='\0') return;
    char op=tok[0][0];
    float v[MOTOR_NUM]={0}, k;
    if (n==1) {
        switch (op) {
        case 'D': case 'X': Arm_Disable(); break;
        case 'E': Arm_Enable(now); break;
        case 'H': Arm_Heartbeat(now); break;
        case 'S': Arm_Stop("STOP"); break;
        case 'F': case 'O': case 'M': Arm_Mode(op,now); break;
        case '?': s_next_status_ms=now; s_stream=true; break;
        case 'K': g_cal_n=0; break;
        case 'C': /* 开始采集一个样本（内部做 100 ms 平均） */
            if ((g_cal_n < CAL_MAX_SAMPLES) && (s_cal_n == 0u)) {
                for (uint8_t i = 0u; i < SERIAL_CMD_MAX_JOINTS; i++) {
                    s_cal_sum_pos[i] = 0.0f;
                    s_cal_sum_tor[i] = s_cal_sum_vel[i] = 0.0f;
                }
                s_cal_n = 1u;              /* 进入采集状态 */
                s_cal_t0 = now;
            }
            break;

        default: break;
        }
    } else if (op=='Z' && n==2 && !strcmp(tok[1],"CONFIRM")) {
        Arm_Zero(now);
    } else if (op=='Z' && n==3 && !strcmp(tok[2],"CONFIRM")) {
        char *end;
        unsigned long mask = strtoul(tok[1],&end,0);
        if (end!=tok[1] && *end=='\0' && mask>0 && mask<=255)
            Arm_ZeroSelected((uint8_t)mask,now);
    } else if (op=='A') {
        if (n!=MOTOR_NUM+1u) return;
        for (int i=0; i<(int)MOTOR_NUM; ++i)
            if (!parse_float(tok[i+1],&v[i])) return;
        Arm_Manual(v,-1,now);
    } else if (op=='J' && n==3 && tok[1][1]=='\0' && tok[1][0]>='1' && tok[1][0]<='8') {
        int i=tok[1][0]-'1';
        if (parse_float(tok[2],&v[i])) Arm_Manual(v,i,now);
    } else if (op=='G' && n==3) {
        if (parse_float(tok[1],v) && parse_float(tok[2],&k)) Arm_Gains(v[0],k);
    } else if (n==2 && parse_float(tok[1],v)) {
        if (op=='N') Arm_Scale(v[0]);
        if (op=='B' && v[0]>=10 && v[0]<=200) s_status_ms=(uint16_t)v[0];
        if (v[0]!=0 && v[0]!=1) return;
        if (op=='T') s_stream=v[0]!=0;
        if (op=='W' || op=='P') Arm_Feedforward(v[0]!=0,op=='P');
        if (op=='U') Arm_Learn(v[0]!=0,now);
    }
}

static void reset_rx(void)
{
    binary_left=0;
    SlaveLink_ResetParser();
    text_active=false;
    s_len=0;
}

void SerialCmd_Init(void)
{
    reset_rx();
    errors=uart_rx_errors();
    s_next_status_ms=0;
}

static void feed(uint8_t b, uint32_t now)
{
    if (now-last_byte>20u) reset_rx();
    last_byte=now;
    if (binary_left) {
        if (binary_left==SLAVE_LINK_FRAME_LEN-1u && b!=SLAVE_LINK_HEAD1) {
            reset_rx();
        } else {
            SlaveLink_Feed(b,now);
            --binary_left;
            return;
        }
    }
    if (b==SLAVE_LINK_HEAD0) {
        reset_rx();
        SlaveLink_Feed(b,now);
        binary_left=SLAVE_LINK_FRAME_LEN-1u;
    } else if (b=='!') {
        text_active=true;
        s_len=0;
    } else if (text_active && (b=='\n' || b=='\r')) {
        text_active=false;
        if (s_len<6 || s_line[s_len-5]!='*') return;
        s_len-=5;
        s_line[s_len]='\0';
        uint16_t crc=SlaveLink_Crc16((const uint8_t *)s_line,s_len);
        for (unsigned i=0; i<4; ++i)
            if (s_line[s_len+1+i]!="0123456789ABCDEF"[(crc>>(12-4*i))&15]) return;
        handle_cmd(s_line,now); /* consume every complete line in order */
    } else if (text_active) {
        if (b<32 || b>126 || s_len>=sizeof(s_line)-1) text_active=false;
        else s_line[s_len++]=(char)b;
    }
}

void SerialCmd_Poll(uint32_t now)
{
    uint8_t rx[SERIAL_CMD_LINE_MAX];
    uint16_t n=uart_rx_read(rx,sizeof rx);
    if (errors!=uart_rx_errors()) {
        errors=uart_rx_errors();
        reset_rx();
        Arm_Stop("UART");
        (void)uart_rx_read(rx,sizeof rx);
        (void)uart_rx_read(rx,sizeof rx);
    } else {
        for (uint16_t i=0; i<n; ++i) feed(rx[i],now);
    }
    if (s_stream && (int32_t)(now-s_next_status_ms)>=0) send_status(now);
}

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
        s_cal_sum_vel[i] += Joint_GetVel(i);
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
                g_cal_vel[cn][i] = s_cal_sum_vel[i] * k;
            }
            g_cal_n = cn + 1u;
        }
        s_cal_n = 0u;
    }
}
