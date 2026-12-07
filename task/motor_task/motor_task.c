/**
 * @file  motor_task.c
 * @brief 1 kHz 电机任务（从臂）：跟随主臂的位置
 *
 * 流程：
 *   上电 → 初始化 CAN → 敲门 → 全部使能 → 设置位置增益
 *        → 循环：收串口位置帧 → 下发给关节（MIT 位置模式）
 *
 * MIT 位置模式：
 *   tor = kp·(q_target − q) + kd·(0 − v)
 *   主臂发来的是"目标角度"，从臂用 kp/kd 追上去。
 *
 * 安全策略：
 *   链路丢失（超时没收到帧）→ 保持当前位置，不会突然掉下来。
 */
#include "motor_task.h"

#include <math.h>

#include "LED.h"
#include "cmsis_os2.h"
#include "global_data.h"
#include "joint.h"
#include "main.h"
#include "motor.h"
#include "serial_cmd.h"
#include "uart.h"
#include "slave_link.h"

/** 上电后等电机内部自检的时间（毫秒） */
#define MOTOR_TASK_POWER_UP_MS 200u

/** 状态灯亮度 */
#define MOTOR_TASK_LED_DIM 32u

/* ============================================================
 *  跟随参数（按手感调整）
 * ============================================================ */

/** 位置刚度：越大越"硬"，跟得越紧，但容易振荡 */
#define FOLLOW_KP 100.0f

/** 阻尼：抑制振荡，越大越"黏" */
#define FOLLOW_KD 1.5f

/* ============================================================
 *  主臂 → 从臂 的换算（零位标定用）
 *
 *   target_j = K_FOLLOW_SIGN[j] × q_master[j] + K_FOLLOW_OFFSET[j]
 *
 * 如果两只机械臂在**同一姿态**下各自置零，这两张表保持默认即可。
 * ============================================================ */

/**
 * 每个关节的传动比修正（位置缩放）。
 *
 *   target = SCALE × q_master
 *
 * 1.0  = 两臂传动比相同
 * 0.5  = 从臂转得是主臂的 2 倍 → 乘 0.5 校正
 * 2.0  = 从臂只转一半      → 乘 2.0 校正
 *
 * 标定方法：主臂转 Δq，量从臂实际转 Δq_f，
 *           SCALE = Δq / Δq_f
 */
static const float K_FOLLOW_SCALE[8] = {
    1.0f, 1.0f, 1.0f, 1.0f, 0.2f, 1.0f, 1.0f, 1.0f,
};

/**
 * 每个关节的方向符号：+1 = 与主臂同向，-1 = 反向。
 *
 * 什么时候需要改：主臂往正方向转，从臂往负方向转 → 改成 -1。
 */
static const float K_FOLLOW_SIGN[8] = {
    -1.0f, -1.0f, +1.0f, -1.0f, +1.0f, +1.0f, +1.0f, +1.0f,
};

/**
 * 每个关节的零点偏置（rad）。
 *
 * 什么时候需要改：两臂零位不一致。摆同一姿态，读两边角度，
 *      offset = 主臂角度 − 从臂角度
 */
static const float K_FOLLOW_OFFSET[8] = {
    0.0f, 0.0f, 0.0f, -0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
};

/**
 * 上电自动置零（标定专用）。
 *
 * 1 = 使能后失能 → 延时 → 把当前姿态记成零点 → 重新使能
 * 0 = 正常使用
 *
 * ⚠ 用法：把两只机械臂摆成**同一姿态**，两边都临时改成 1，各烧一次，
 *        置零完成后改回 0。
 */
#define ZERO_ON_BOOT 0   /* 不再上电自动置零，零点由驱动器保存 */

/**
 * 个别关节上电置零：blt0 = J1, bit1 = J2 ... bit7 = EE。
 * 置零命令发给驱动器，驱动器自己保存。
 */
#define ZERO_ON_BOOT_MASK 0x00u   /* 上电不置零：只读当前位置，在原位使能 */   /* 不再上电自动置零：保持零点稳定，重力补偿才有效 */

/** 置零前等待电机停稳的时间（毫秒） */
#define ZERO_ON_BOOT_SETTLE_MS 300u

/* ============================================================
 *  重力前馈（自标定拟合结果）
 *
 *  数据来源：从臂在 9 个静止姿态下读到的"驱动器输出力矩"
 *           （MIT 稳态时输出力矩 = 重力负载）
 *
 *  拟合模型（残差 RMS ≈ 0.09 N·m）：
 *    t2 = A·cos(q2) + B·sin(q2) + C·cos(q2+q4) + D·sin(q2+q4) + E
 *    t4 = F·cos(q2+q4) + G·sin(q2+q4) + H
 *
 *  这个力矩作为 MIT 帧的 t_ff 下发，位置环（kp/kd）只需处理小偏差。
 * ============================================================ */

/** 重力前馈总开关 */
#define FF_ENABLE 1

/** 重力补偿常开（不依赖上位机 W 命令） */
#define FF_ALWAYS 0

/** 前馈力度系数（1.0 = 按拟合值；觉得顶过头就调到 0.8） */
#define FF2_SCALE 1.0f

/**
 * 手动模式的目标限速（rad/s）。
 *
 * 界面的目标如果突然跳很远（比如刚连上时全是 0），
 * 这里把目标的变化速度限制住，手臂就不会猛地冲过去。
 */
#define JOG_MAX_SPEED 5.0f

/** 所有模式通用的目标速度上限（rad/s），防止大角度跳变 */
#define GLOBAL_MAX_SPEED 5.0f

/** 目标与当前实际位置之间的最大偏差（rad），超过就先钳住 */
#define MAX_TARGET_ERR 0.8f

/** 补偿模式下的阻尼（防止自由滑动太快） */
#define COMP_KD 0.6f

/** J4 前馈力度系数（0.95：偏小会下垂，偏大会顶手） */
#define FF4_SCALE 1.00f

/* J2 的拟合系数 */
#define FF2_A 5.0836f
#define FF2_B 0.8437f
#define FF2_C (-2.5028f)
#define FF2_D 0.1320f
#define FF2_E (-1.7413f)

/* J3 的拟合系数（粗糙：残差 RMS 0.42 N·m，J3 数据有滞后） */
#define FF3_A (-3.0567f)   /* sin(q3) */
#define FF3_B (-1.1735f)   /* cos(q3) */
#define FF3_C 0.8606f      /* 常数 */

/** J3 前馈力度系数 */
#define FF3_SCALE 0.85f

/* J4 的拟合系数 */
#define FF4_F (-1.4141f)
#define FF4_G (-0.2582f)
#define FF4_H (-0.4170f)

/* J5 的拟合系数（28 组样本合并拟合，残差 RMS 0.42 N·m）：
 *   t5 = -0.359·sin(q5) - 2.542·cos(q5) + 0.538·sin(q3) - 0.132·cos(q3) + 2.417
 */
#define FF5_A (-0.359f)   /* sin(q5) */
#define FF5_B (-2.542f)   /* cos(q5) */
#define FF5_C 0.538f      /* sin(q3) */
#define FF5_D (-0.132f)   /* cos(q3) */
#define FF5_E 2.417f      /* 常数 */

/** J5 前馈力度系数（残差偏大，故意欠补偿，避免顶手） */
#define FF5_SCALE 0.7f

/**
 * 静止时的补偿积分修正。
 *
 * 原理：手臂原地保持时
 *     kp × (目标 − 实际) = 重力 − 前馈
 * 把这个残差慢慢累加进补偿，下垂就会自动消失。
 */
static float s_trim_acc[8] = {0};

/** 上电后强制目标=实测位置，直到此时刻（ms） */
static volatile uint32_t s_boot_hold_until = 0u;

/* ============================================================
 *  重力力矩在线学习网格
 *
 *  思路：MIT 前馈靠公式总会有残差；这里直接在 (q2, q4) 平面上
 *  建一张 7×7 的表，运行中"静止保持"时把残差学进去，
 *  之后用双线性插值取用 —— 相当于记住每个姿态需要多少力矩。
 * ============================================================ */

#define GMAP_N      7u          /* 每轴格点数 */
#define GMAP_J      4u          /* J2/J3/J4/J5 */

static float    s_gmap[GMAP_N][GMAP_N][GMAP_J];
static uint8_t  s_gmap_cnt[GMAP_N][GMAP_N];

/* q2 ∈ [0, π]，q4 ∈ [-π, 0] */
#define GMAP_Q2_MIN 0.0f
#define GMAP_Q2_MAX 3.1416f
#define GMAP_Q4_MIN (-3.1416f)
#define GMAP_Q4_MAX 0.0f

/** 网格单元学习速度 */
#define GMAP_KI 0.0006f

/** 网格成熟度阈值：格点学够这么多拍才算可信 */
#define GMAP_MATURE 40u

/** 双线性插值取力矩；同时输出成熟度 0~1，未成熟时平滑回落到模型 */
static void Gravity_MapGet(float q2, float q4, float out[GMAP_J], float *valid)
{
    float fx = (q2 - GMAP_Q2_MIN) / (GMAP_Q2_MAX - GMAP_Q2_MIN) * (float)(GMAP_N - 1u);
    float fy = (q4 - GMAP_Q4_MIN) / (GMAP_Q4_MAX - GMAP_Q4_MIN) * (float)(GMAP_N - 1u);

    if (fx < 0.0f) { fx = 0.0f; }
    if (fy < 0.0f) { fy = 0.0f; }
    if (fx > (float)(GMAP_N - 1u)) { fx = (float)(GMAP_N - 1u); }
    if (fy > (float)(GMAP_N - 1u)) { fy = (float)(GMAP_N - 1u); }

    const uint8_t x0 = (uint8_t)fx;
    const uint8_t y0 = (uint8_t)fy;
    const uint8_t x1 = (x0 + 1u < GMAP_N) ? (uint8_t)(x0 + 1u) : x0;
    const uint8_t y1 = (y0 + 1u < GMAP_N) ? (uint8_t)(y0 + 1u) : y0;
    const float ax = fx - (float)x0;
    const float ay = fy - (float)y0;

    for (uint8_t j = 0u; j < GMAP_J; j++) {
        const float v00 = s_gmap[y0][x0][j];
        const float v01 = s_gmap[y0][x1][j];
        const float v10 = s_gmap[y1][x0][j];
        const float v11 = s_gmap[y1][x1][j];

        out[j] = ((v00 * (1.0f - ax)) + (v01 * ax)) * (1.0f - ay) +
                 ((v10 * (1.0f - ax)) + (v11 * ax)) * ay;
    }

    /* 成熟度 = 周围四格中最少的那个 */
    uint8_t cmin = s_gmap_cnt[y0][x0];
    if (s_gmap_cnt[y0][x1] < cmin) { cmin = s_gmap_cnt[y0][x1]; }
    if (s_gmap_cnt[y1][x0] < cmin) { cmin = s_gmap_cnt[y1][x0]; }
    if (s_gmap_cnt[y1][x1] < cmin) { cmin = s_gmap_cnt[y1][x1]; }

    *valid = (float)cmin / (float)GMAP_MATURE;
    if (*valid > 1.0f) { *valid = 1.0f; }
}

/** 把残差按双线性权重写进网格 */
static void Gravity_MapLearn(float q2, float q4, const float d[GMAP_J])
{
    float fx = (q2 - GMAP_Q2_MIN) / (GMAP_Q2_MAX - GMAP_Q2_MIN) * (float)(GMAP_N - 1u);
    float fy = (q4 - GMAP_Q4_MIN) / (GMAP_Q4_MAX - GMAP_Q4_MIN) * (float)(GMAP_N - 1u);

    if (fx < 0.0f) { fx = 0.0f; }
    if (fy < 0.0f) { fy = 0.0f; }
    if (fx > (float)(GMAP_N - 1u)) { fx = (float)(GMAP_N - 1u); }
    if (fy > (float)(GMAP_N - 1u)) { fy = (float)(GMAP_N - 1u); }

    const uint8_t x0 = (uint8_t)fx;
    const uint8_t y0 = (uint8_t)fy;
    const uint8_t x1 = (x0 + 1u < GMAP_N) ? (uint8_t)(x0 + 1u) : x0;
    const uint8_t y1 = (y0 + 1u < GMAP_N) ? (uint8_t)(y0 + 1u) : y0;
    const float ax = fx - (float)x0;
    const float ay = fy - (float)y0;

    const float w[4] = {
        (1.0f - ax) * (1.0f - ay), ax * (1.0f - ay),
        (1.0f - ax) * ay,          ax * ay
    };
    const uint8_t xi[4] = { x0, x1, x0, x1 };
    const uint8_t yi[4] = { y0, y0, y1, y1 };

    for (uint8_t c = 0u; c < 4u; c++) {
        if (w[c] < 0.01f) {
            continue;
        }
        for (uint8_t j = 0u; j < GMAP_J; j++) {
            float v = s_gmap[yi[c]][xi[c]][j] + (d[j] * w[c]);

            if (v > 5.0f) { v = 5.0f; }
            else if (v < -5.0f) { v = -5.0f; }
            s_gmap[yi[c]][xi[c]][j] = v;

        /* 向四邻轻微扩散，让网格平滑过渡（权重 1/8） */
        const float spread = d[j] * w[c] * 0.125f;
        const int8_t dx[4] = { -1, 1, 0, 0 };
        const int8_t dy[4] = { 0, 0, -1, 1 };

        for (uint8_t n = 0u; n < 4u; n++) {
            const int nx = (int)xi[c] + dx[n];
            const int ny = (int)yi[c] + dy[n];

            if ((nx < 0) || (ny < 0) || (nx >= (int)GMAP_N) || (ny >= (int)GMAP_N)) {
                continue;
            }
            float v2 = s_gmap[ny][nx][j] + spread;

            if (v2 > 5.0f) { v2 = 5.0f; }
            else if (v2 < -5.0f) { v2 = -5.0f; }
            s_gmap[ny][nx][j] = v2;

            if (s_gmap_cnt[ny][nx] < 200u) {
                s_gmap_cnt[ny][nx]++;    /* 邻格成熟度涨得慢一些 */
            }
        }
        }
        if (s_gmap_cnt[yi[c]][xi[c]] < 255u) {
            s_gmap_cnt[yi[c]][xi[c]]++;
        }
    }
}



/** 积分速度（每 1 ms 累加 系数 × kp × 误差） */
#define TRIM_KI 0.0005f

/** 积分修正上限（N·m） */
#define TRIM_MAX 3.0f

/** 掉线自动重连周期（毫秒），0 = 关闭 */
#define MOTOR_RECOVER_PERIOD_MS 500u

/**
 * @brief 1 kHz 电机任务入口。
 * @param argument FreeRTOS 线程参数，本任务不使用
 */
void Motor_Task(void *argument)
{
    uint8_t enabled;

    (void)argument;

    /* ---------- 1) 上电：两个电机口 + 5V ---------- */
    Motor_PowerOn();
    osDelay(MOTOR_TASK_POWER_UP_MS);

    /* ---------- 2) 板载指示灯 ---------- */
    LED_init();

    /* ---------- 3) 初始化：按 K_CFG 启动 CAN1 / CAN2 ---------- */
    Motor_Init();

    /* ---------- 4) 敲门：逐台发零刚度帧，等应答 ---------- */
    Motor_Probe(HAL_GetTick());

    /* ---------- 5) 关节表初始化 ---------- */
    Joint_Init();       /* kp=0, kd=0，目标对齐实测位置 */

    /* 先等一圈反馈，确认能读到真实角度再使能 */
    for (uint8_t k = 0u; k < 30u; k++) {
        Joint_Update(HAL_GetTick());
        osDelay(10u);
    }

#if (ZERO_ON_BOOT_MASK != 0u)
    /* ---- 指定关节上电置零：把当前姿态记成 0，再使能 ---- */
    {
        uint8_t zeroed = 0u;

        for (uint8_t j = 0u; j < Joint_GetCount(); j++) {
            if ((ZERO_ON_BOOT_MASK & (1u << j)) != 0u) {
                if (Motor_SetZero(j)) {
                    zeroed++;
                }
            }
        }
        if (zeroed > 0u) {
            osDelay(80u);              /* 等驱动器写完零位 */
            for (uint8_t k = 0u; k < 10u; k++) {
                Joint_Update(HAL_GetTick());
                osDelay(10u);
            }
        }
    }
#endif

    /* 用"刚读到的角度"作为目标；上电不使能，等网页端命令 */
    for (uint8_t j = 0u; j < Joint_GetCount(); j++) {
        Joint_SetPos(j, Joint_GetPos(j));
        Joint_SetGain(j, 0.0f, 0.0f);      /* 零刚度：失能状态下只通信不发力 */
    }

    enabled = 0u;       /* 不自动使能，等网页点「使能」 */

    /* 上电后 1 秒内强制目标跟住实测位置，防止任何跳变 */
    s_boot_hold_until = HAL_GetTick() + 1000u;

    /* ---------- 6) 启动主臂链路接收 ---------- */
    SlaveLink_Init();

    /* 上位机命令解析器 + 示教缓冲 */
    SerialCmd_Init();

    /* 状态灯：绿 = 全部在线，黄 = 部分在线，红 = 一台都没有 */
    if (enabled == 0u) {
        LED_set_color(MOTOR_TASK_LED_DIM, 0u, 0u);
    } else if (enabled < Joint_GetCount()) {
        LED_set_color(MOTOR_TASK_LED_DIM, MOTOR_TASK_LED_DIM, 0u);
    } else {
        LED_set_color(0u, MOTOR_TASK_LED_DIM, 0u);
    }

    g_global.system_running = 1u;

    /* ---------- 7) 主循环：收位置 → 下发 → 维持通信 ---------- */
    for (;;) {
        const uint32_t now = HAL_GetTick();

        /* ① 维持电机通信（收反馈 + 按期发 MIT 帧） */
        Joint_Update(now);


#if (FF_ENABLE != 0)
        /* ---- 重力前馈力矩（本拍算一次，下面各模式共用） ---- */
        const float ffg = SerialCmd_GetFfScale();   /* 界面的补偿力度 */
        const float ff_q2 = Joint_GetPos(1);
        const float ff_q4 = Joint_GetPos(3);
        const float ff_s  = ff_q2 + ff_q4;
        const float ff2 = ffg * ((FF2_A * cosf(ff_q2)) + (FF2_B * sinf(ff_q2)) +
                          (FF2_C * cosf(ff_s))  + (FF2_D * sinf(ff_s)) + FF2_E);
        const float ff_q3 = Joint_GetPos(2);
        const float ff3 = ffg * ((FF3_A * sinf(ff_q3)) + (FF3_B * cosf(ff_q3)) + FF3_C);
        const float ff4 = ffg * ((FF4_F * cosf(ff_s)) + (FF4_G * sinf(ff_s)) + FF4_H);
        const float ff_q5 = Joint_GetPos(4);
        const float ff5 = ffg * ((FF5_A * sinf(ff_q5)) + (FF5_B * cosf(ff_q5)) +
                          (FF5_C * sinf(ff_q3)) + (FF5_D * cosf(ff_q3)) + FF5_E);
#endif
        /* ② 读串口一次，分发给两个解析器（主臂帧 / 上位机文本命令） */
        {
            uint8_t rx[SERIAL_CMD_LINE_MAX];
            const uint16_t n = uart_rx_read(rx, (uint16_t)sizeof(rx));

            for (uint16_t i = 0u; i < n; i++) {
                SlaveLink_Feed(rx[i], now);
                SerialCmd_Feed(rx[i]);
            }
            SerialCmd_Poll(now);
        }

        /* 模式切换时：把重力补偿模型值预装进积分修正，
           这样从补偿模式切到手动不会先下垂一下 */
        {
            static uint8_t s_last_mode = 0xFFu;
            const uint8_t cur_mode = SerialCmd_GetMode();

            if (cur_mode != s_last_mode) {
                if (cur_mode == SERIAL_CMD_MODE_MANUAL) {
                    /* 切到手动时清空积分，重新积累 */
                    s_trim_acc[1] = 0.0f;
                    s_trim_acc[2] = 0.0f;
                    s_trim_acc[3] = 0.0f;
                    s_trim_acc[4] = 0.0f;
                }
                s_last_mode = cur_mode;
            }
        }

        /* 重力网格查表（在线学习的结果） */
        float gmap[GMAP_J];
        float gmap_k = 0.0f;
        Gravity_MapGet(Joint_GetPos(1), Joint_GetPos(3), gmap, &gmap_k);

        /* ③ 按模式决定"目标角"和"力矩" */

        if (SerialCmd_GetMode() == SERIAL_CMD_MODE_COMP) {
            /* 补偿模式：kp=0，只出重力补偿力矩，可以手推 */
            const uint8_t cnt = Joint_GetCount();

            for (uint8_t j = 0u; j < cnt; j++) {
                Joint_SetGain(j, 0.0f, COMP_KD);
                Joint_SetPos(j, Joint_GetPos(j));   /* 目标跟住当前位置 */
                Joint_SetTorque(j, 0.0f);
            }
#if (FF_ENABLE != 0)
            Joint_SetTorque(1u, (FF2_SCALE * ff2) + SerialCmd_GetFfTrim(1u));
            Joint_SetTorque(2u, (FF3_SCALE * ff3) + SerialCmd_GetFfTrim(2u));
            Joint_SetTorque(3u, (FF4_SCALE * ff4) + SerialCmd_GetFfTrim(3u));
            Joint_SetTorque(4u, (FF5_SCALE * ff5) + SerialCmd_GetFfTrim(4u));
#endif
        } else if (SerialCmd_IsManual()) {
            /* ④a 手动模式：用界面下发的目标角 */
            float qt[SERIAL_CMD_MAX_JOINTS];
            const uint8_t nt = SerialCmd_GetTargets(qt, SERIAL_CMD_MAX_JOINTS);

            /* 静止保持时学习重力网格：用"kp×误差"估计该姿态需要的总力矩，
               与当前预测（模型+网格）比较，按比例收敛进去 */
            {
                const float model_pred[GMAP_J] = {
                    FF2_SCALE * ff2, FF3_SCALE * ff3, FF4_SCALE * ff4, FF5_SCALE * ff5
                };
                float d[GMAP_J] = { 0.0f, 0.0f, 0.0f, 0.0f };
                uint8_t learnable = 0u;

                for (uint8_t m = 0u; m < GMAP_J; m++) {
                    const uint8_t j = (uint8_t)(m + 1u);      /* J2..J5 */
                    const float vj = Joint_GetVel(j);
                    const float ej = qt[j] - Joint_GetPos(j);

                    if ((vj < 0.10f) && (vj > -0.10f) && (ej < 0.10f) && (ej > -0.10f)) {
                        const float est = SerialCmd_GetKp() * ej;         /* 需要的总力矩 */
                        const float cur = model_pred[m] + gmap[m];        /* 当前预测 */

                        d[m] = GMAP_KI * (est - cur);
                        learnable++;
                    }
                }
                if (learnable > 0u) {
                    Gravity_MapLearn(Joint_GetPos(1), Joint_GetPos(3), d);
                }
            }

            /* 目标限速：每 1 ms 最多走 JOG_MAX_SPEED×0.001 rad，防止猛地冲过去 */
            const float jog_step = JOG_MAX_SPEED * 0.001f;

            for (uint8_t j = 0u; j < nt; j++) {
                float want = qt[j];

                /* 误差钳位：目标离实际太远就先拽住 */
                const float e = want - Joint_GetPos(j);
                if (e > MAX_TARGET_ERR) {
                    want = Joint_GetPos(j) + MAX_TARGET_ERR;
                } else if (e < -MAX_TARGET_ERR) {
                    want = Joint_GetPos(j) - MAX_TARGET_ERR;
                }

                float tgt = Joint_GetPosRef(j);   /* 当前目标 */
                const float d = want - tgt;

                if (d > jog_step) {
                    tgt += jog_step;
                } else if (d < -jog_step) {
                    tgt -= jog_step;
                } else {
                    tgt = want;
                }
                Joint_SetPos(j, tgt);
            }
#if (FF_ENABLE != 0)
            if (SerialCmd_IsPlayFf()) {
                /* 回放：模型 + 学习网格 */
                Joint_SetTorque(1u, (FF2_SCALE * ff2) + (gmap[0] * gmap_k));
                Joint_SetTorque(2u, (FF3_SCALE * ff3) + (gmap[1] * gmap_k));
                Joint_SetTorque(3u, (FF4_SCALE * ff4) + (gmap[2] * gmap_k));
                Joint_SetTorque(4u, (FF5_SCALE * ff5) + (gmap[3] * gmap_k));
            } else {
                /* 普通手动：不加重力补偿（按要求），但仍在后台学习网格 */
                Joint_SetTorque(1u, 0.0f);
                Joint_SetTorque(2u, 0.0f);
                Joint_SetTorque(3u, 0.0f);
                Joint_SetTorque(4u, 0.0f);
            }
#endif
        } else if (SlaveLink_IsAlive(now)) {
            /* ④b 主臂在线：把目标位置下发出去 */
            float q[SLAVE_LINK_MAX_JOINTS];
            const uint8_t nf = SlaveLink_GetPositions(q, SLAVE_LINK_MAX_JOINTS);

            for (uint8_t j = 0u; j < nf; j++) {
                float want = (K_FOLLOW_SIGN[j] * K_FOLLOW_SCALE[j] * q[j]) + K_FOLLOW_OFFSET[j];

                /* ① 误差钳位：目标离实际太远就先拽住 */
                const float err = want - Joint_GetPos(j);
                if (err > MAX_TARGET_ERR) {
                    want = Joint_GetPos(j) + MAX_TARGET_ERR;
                } else if (err < -MAX_TARGET_ERR) {
                    want = Joint_GetPos(j) - MAX_TARGET_ERR;
                }

                /* ② 速度限幅：每 1 ms 最多走 GLOBAL_MAX_SPEED×0.001 rad */
                const float step = GLOBAL_MAX_SPEED * 0.001f;
                float tgt = Joint_GetPosRef(j);
                const float d = want - tgt;
                if (d > step) { tgt += step; }
                else if (d < -step) { tgt -= step; }
                else { tgt = want; }

                Joint_SetPos(j, tgt);
            }
#if (FF_ENABLE != 0)
            /* 该模式不做重力前馈 */
            for (uint8_t j = 0u; j < 4u; j++) { Joint_SetTorque(j, 0.0f); }
#endif
        } else {
            /* ④c 主臂掉线：保持当前位置（不松力、不跳变） */
            for (uint8_t j = 0u; j < Joint_GetCount(); j++) {
                Joint_SetPos(j, Joint_GetPos(j));
            }
#if (FF_ENABLE != 0)
            /* 该模式不做重力前馈 */
            for (uint8_t j = 0u; j < 4u; j++) { Joint_SetTorque(j, 0.0f); }
#endif
        }


        SerialCmd_CalTick(now);

        /* 上电保护期：不管什么模式，目标都锁在当前实测位置 */
        if ((int32_t)(s_boot_hold_until - now) > 0) {
            for (uint8_t j = 0u; j < Joint_GetCount(); j++) {
                Joint_SetPos(j, Joint_GetPos(j));
            }
        }

        g_global.online_count = Joint_OnlineCount();
        g_global.loop_tick++;

        osDelay(1u);
    }
}
