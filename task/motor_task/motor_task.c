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

#include "LED.h"
#include "cmsis_os2.h"
#include "global_data.h"
#include "joint.h"
#include "main.h"
#include "motor.h"
#include "slave_link.h"

/** 上电后等电机内部自检的时间（毫秒） */
#define MOTOR_TASK_POWER_UP_MS 200u

/** 状态灯亮度 */
#define MOTOR_TASK_LED_DIM 32u

/* ============================================================
 *  跟随参数（按手感调整）
 * ============================================================ */

/** 位置刚度：越大越"硬"，跟得越紧，但容易振荡 */
#define FOLLOW_KP 30.0f

/** 阻尼：抑制振荡，越大越"黏" */
#define FOLLOW_KD 1.0f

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
#define ZERO_ON_BOOT 1

/** 置零前等待电机停稳的时间（毫秒） */
#define ZERO_ON_BOOT_SETTLE_MS 300u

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

    /* ---------- 5) 关节表初始化 + 全部使能 ---------- */
    Joint_Init(); /* kp=0, kd=0，位置目标对齐实测位置 */
    enabled = Joint_EnableAll(HAL_GetTick());

    /* 全部关节设成位置跟随的增益 */
    for (uint8_t j = 0u; j < Joint_GetCount(); j++) {
        Joint_SetGain(j, FOLLOW_KP, FOLLOW_KD);
        Joint_SetPos(j, Joint_GetPos(j)); /* 目标先对齐当前位置，避免使能瞬间跳 */
    }

#if (ZERO_ON_BOOT != 0)
    /* ---------- 标定：把当前姿态记成零点 ---------- */
    Joint_DisableAll();
    osDelay(ZERO_ON_BOOT_SETTLE_MS);
    (void)Joint_SetZeroAll();
    osDelay(50u);
    (void)Joint_EnableAll(HAL_GetTick());

    for (uint8_t j = 0u; j < Joint_GetCount(); j++) {
        Joint_SetGain(j, FOLLOW_KP, FOLLOW_KD);
        Joint_SetPos(j, Joint_GetPos(j));
    }
#endif

    /* ---------- 6) 启动主臂链路接收 ---------- */
    SlaveLink_Init();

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

        /* ② 解析串口收到的位置同步帧 */
        SlaveLink_Poll(now);

        if (SlaveLink_IsAlive(now)) {
            /* ③ 主臂在线：把目标位置下发出去 */
            float q[SLAVE_LINK_MAX_JOINTS];
            const uint8_t n = SlaveLink_GetPositions(q, SLAVE_LINK_MAX_JOINTS);

            for (uint8_t j = 0u; j < n; j++) {
                Joint_SetPos(j, (K_FOLLOW_SIGN[j] * K_FOLLOW_SCALE[j] * q[j]) + K_FOLLOW_OFFSET[j]);
            }
        } else {
            /* ④ 主臂掉线：保持当前位置（不松力、不跳变） */
            for (uint8_t j = 0u; j < Joint_GetCount(); j++) {
                Joint_SetPos(j, Joint_GetPos(j));
            }
        }

#if (MOTOR_RECOVER_PERIOD_MS != 0u)
        /* ⑤ 电机掉线自动重连 */
        {
            static uint32_t s_next_recover_ms = 0u;

            if ((int32_t)(now - s_next_recover_ms) >= 0) {
                s_next_recover_ms = now + MOTOR_RECOVER_PERIOD_MS;

                for (uint8_t j = 0u; j < Joint_GetCount(); j++) {
                    if (!Joint_IsOnline(j)) {
                        (void)Joint_Recover(j, now);
                    }
                }
            }
        }
#endif

        g_global.online_count = Joint_OnlineCount();
        g_global.loop_tick++;

        osDelay(1u);
    }
}
