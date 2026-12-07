/**
 * @file  joint.c
 * @brief 关节层：按"关节编号"操作每台电机（控制 / 读取 / 收发）
 *
 * 分层：joint → motor → can
 *       数据实体是 g_joint_j1..g_joint_j7（application/global_data.c），
 *       这里只做指令缓存、批量下发、反馈回填；
 *       编码 / 收发 / 健康检查由 motor 层负责。
 *
 * 典型用法（放在你自己的任务里）：
 *    Joint_Init();                     // 需在 Motor_Init() 之后
 *    Joint_EnableAll(HAL_GetTick());
 *    for (;;) {
 *        Joint_Update(HAL_GetTick());  // 1 kHz
 *        osDelay(1);
 *    }
 *
 * 控制某个关节：
 *    Joint_SetGain(2, 20.0f, 1.0f);    // J3：kp=20, kd=1
 *    Joint_SetPos(2, 1.2f);            // J3：目标 1.2 rad
 *
 * 读取某个关节：
 *    float p = Joint_GetPos(2);
 *    bool  ok = Joint_IsOnline(2);
 */
#include "joint.h"

#include <stddef.h>

#include "global_data.h"

/** 已初始化标记 */
static bool s_inited = false;

/** 当前有效关节数（= K_CFG 表项数） */
static uint8_t s_count = 0u;

/* ============================================================
 *  内部函数
 * ============================================================ */

/**
 * @brief 把关节指令推给电机层（只写寄存器，不发帧）。
 */
static void Joint_PushCmd(void)
{
    for (uint8_t i = 0u; i < s_count; i++) {
        const joint_t *j = g_joint_list[i];

        Motor_SetMit(i, j->target, j->vel, j->kp, j->kd, j->tor);
    }
}

/**
 * @brief 把电机反馈回填到关节结构体。
 */
static void Joint_SyncFeedback(void)
{
    for (uint8_t i = 0u; i < s_count; i++) {
        const motor_t *m = Motor_Get(i);
        joint_t *j = g_joint_list[i];

        if (m == NULL) {
            continue;
        }

        j->pos = m->pos;
        j->pos_vel = m->vel;
        j->pos_tor = m->tor;
        j->fault = m->fault;
        j->online = Motor_IsOnline(i) ? 1u : 0u;
    }
}

/* ============================================================
 *  一、初始化
 * ============================================================ */

/**
 * @brief 初始化关节表。
 */
void Joint_Init(void)
{
    const uint8_t n = Motor_GetCount();

    /* 1) 全部置为"零刚度 + 小阻尼"，不发力 */
    for (uint8_t i = 0u; i < JOINT_NUM; i++) {
        joint_t *j = g_joint_list[i];

        j->num = i;
        j->bus = 0u;
        j->can_id = 0u;
        j->master_id = 0u;
        j->target = 0.0f;
        j->vel = 0.0f;
        j->kp = 0.0f;
        j->kd = JOINT_DEFAULT_KD;
        j->tor = 0.0f;
        j->pos = 0.0f;
        j->pos_vel = 0.0f;
        j->pos_tor = 0.0f;
        j->online = 0u;
        j->fault = 0u;
    }

    /* 2) 从电机配置拷贝身份信息（总线 / CAN ID / Master ID） */
    for (uint8_t i = 0u; (i < n) && (i < JOINT_NUM); i++) {
        const motor_t *m = Motor_Get(i);
        joint_t *j = g_joint_list[i];

        if (m == NULL) {
            continue;
        }

        j->bus = (uint8_t)m->bus;
        j->can_id = m->can_id;
        j->master_id = m->rsp_id;

        /* 位置目标对齐实测位置，避免使能瞬间阶跃 */
        j->target = m->pos;
        j->pos = m->pos;
        j->fault = m->fault;
    }

    s_count = (n < JOINT_NUM) ? n : (uint8_t)JOINT_NUM;
    s_inited = true;
}

/* ============================================================
 *  二、使能 / 失能
 * ============================================================ */

/**
 * @brief 使能指定关节。
 */
bool Joint_Enable(uint8_t j, uint32_t now_ms)
{
    if (j >= s_count) {
        return false;
    }

    /* 使能前先写死安全指令：零刚度 + 小阻尼 + 无前馈 */
    g_joint_list[j]->kp = 0.0f;
    g_joint_list[j]->kd = JOINT_DEFAULT_KD;
    g_joint_list[j]->tor = 0.0f;
    g_joint_list[j]->vel = 0.0f;

    return Motor_Enable(j, now_ms);
}

/**
 * @brief 失能指定关节。
 */
void Joint_Disable(uint8_t j)
{
    if (j >= s_count) {
        return;
    }

    Motor_Disable(j);
    g_joint_list[j]->online = 0u;
}

/**
 * @brief 全部使能。
 */
uint8_t Joint_EnableAll(uint32_t now_ms)
{
    if (!s_inited) {
        Joint_Init();
    }

    /* 先把所有关节置为安全指令，再统一使能 */
    for (uint8_t i = 0u; i < s_count; i++) {
        g_joint_list[i]->kp = 0.0f;
        g_joint_list[i]->kd = JOINT_DEFAULT_KD;
        g_joint_list[i]->tor = 0.0f;
        g_joint_list[i]->vel = 0.0f;
    }

    return Motor_EnableAll(now_ms);
}

/**
 * @brief 全部失能。
 */
void Joint_DisableAll(void)
{
    Motor_DisableAll();

    for (uint8_t i = 0u; i < s_count; i++) {
        g_joint_list[i]->online = 0u;
    }
}

/**
 * @brief 全部重新使能。
 */
uint8_t Joint_RestartAll(uint32_t now_ms)
{
    return Motor_RestartAll(now_ms);
}

/**
 * @brief 尝试恢复单个掉线关节。
 */
bool Joint_Recover(uint8_t j, uint32_t now_ms)
{
    if (j >= s_count) {
        return false;
    }

    return Motor_Recover(g_joint_list[j]->num, now_ms);
}

/* ============================================================
 *  三、下发指令
 * ============================================================ */

/**
 * @brief 设置 MIT 五元组。
 */

/**
 * @brief 把指定关节的当前位置设为 0 点。
 */
bool Joint_SetZero(uint8_t j)
{
    if (j >= s_count) {
        return false;
    }

    if (!Motor_SetZero(j)) {
        return false;
    }

    /* 驱动器已把位置给定清 0，本地指令跟着清 */
    g_joint_list[j]->target = 0.0f;
    g_joint_list[j]->vel = 0.0f;
    g_joint_list[j]->pos = 0.0f;
    g_joint_list[j]->pos_vel = 0.0f;

    return true;
}

/**
 * @brief 所有关节逐个置零。
 */
uint8_t Joint_SetZeroAll(void)
{
    uint8_t n = 0u;

    for (uint8_t i = 0u; i < s_count; i++) {
        if (Motor_SetZero(i)) {
            n++;
            g_joint_list[i]->target = 0.0f;
            g_joint_list[i]->vel = 0.0f;
            g_joint_list[i]->pos = 0.0f;
            g_joint_list[i]->pos_vel = 0.0f;
        }
    }

    return n;
}

/**
 * @brief 清除指定关节的驱动器故障。
 */
bool Joint_ClearFault(uint8_t j)
{
    if (j >= s_count) {
        return false;
    }

    return Motor_ClearFault(j);
}

/**
 * @brief 清除所有关节的故障。
 */
uint8_t Joint_ClearFaultAll(void)
{
    uint8_t n = 0u;

    for (uint8_t i = 0u; i < s_count; i++) {
        if (Motor_ClearFault(i)) {
            n++;
        }
    }

    return n;
}

/* ============================================================
 *  三、下发指令
 * ============================================================ */

/**
 * @brief 设置 MIT 五元组。
 */

void Joint_SetMit(uint8_t j, float pos, float vel, float kp, float kd, float tor)
{
    joint_t *jt;

    if (j >= s_count) {
        return;
    }

    jt = g_joint_list[j];
    jt->target = pos;
    jt->vel = vel;
    jt->kp = kp;
    jt->kd = kd;
    jt->tor = tor;
}

/**
 * @brief 只改目标位置。
 */
void Joint_SetPos(uint8_t j, float pos)
{
    if (j >= s_count) {
        return;
    }

    g_joint_list[j]->target = pos;
}

/**
 * @brief 只改目标速度。
 */
void Joint_SetVel(uint8_t j, float vel)
{
    if (j >= s_count) {
        return;
    }

    g_joint_list[j]->vel = vel;
}

/**
 * @brief 设定刚度 / 阻尼。
 */
void Joint_SetGain(uint8_t j, float kp, float kd)
{
    if (j >= s_count) {
        return;
    }

    g_joint_list[j]->kp = kp;
    g_joint_list[j]->kd = kd;
}

/**
 * @brief 设定前馈力矩。
 */
void Joint_SetTorque(uint8_t j, float tor)
{
    if (j >= s_count) {
        return;
    }

    g_joint_list[j]->tor = tor;
}

/**
 * @brief 只给阻尼。
 */
void Joint_Damping(uint8_t j, float kd)
{
    if (j >= s_count) {
        return;
    }

    g_joint_list[j]->kp = 0.0f;
    g_joint_list[j]->tor = 0.0f;
    g_joint_list[j]->kd = kd;
}

/**
 * @brief 完全松开。
 */
void Joint_Release(uint8_t j)
{
    if (j >= s_count) {
        return;
    }

    g_joint_list[j]->kp = 0.0f;
    g_joint_list[j]->kd = 0.0f;
    g_joint_list[j]->tor = 0.0f;
}

/* ============================================================
 *  四、读取信息
 * ============================================================ */

/**
 * @brief 取完整关节数据。
 */
const joint_t *Joint_Get(uint8_t j)
{
    if (j >= JOINT_NUM) {
        return NULL;
    }

    return g_joint_list[j];
}

/**
 * @brief 取实测位置。
 */
float Joint_GetPos(uint8_t j)
{
    if (j >= s_count) {
        return 0.0f;
    }

    return g_joint_list[j]->pos;
}

/**
 * @brief 取实测速度。
 */
float Joint_GetVel(uint8_t j)
{
    if (j >= s_count) {
        return 0.0f;
    }

    return g_joint_list[j]->pos_vel;
}

/**
 * @brief 取实测力矩。
 */
float Joint_GetTor(uint8_t j)
{
    if (j >= s_count) {
        return 0.0f;
    }

    return g_joint_list[j]->pos_tor;
}

/**
 * @brief 取目标位置。
 */
float Joint_GetPosRef(uint8_t j)
{
    if (j >= s_count) {
        return 0.0f;
    }

    return g_joint_list[j]->target;
}

/**
 * @brief 取故障码。
 */
uint8_t Joint_GetFault(uint8_t j)
{
    if (j >= s_count) {
        return 0xFFu;
    }

    return g_joint_list[j]->fault;
}

/**
 * @brief 是否在线。
 */
bool Joint_IsOnline(uint8_t j)
{
    if (j >= s_count) {
        return false;
    }

    return (g_joint_list[j]->online != 0u);
}

/**
 * @brief 关节总数。
 */
uint8_t Joint_GetCount(void)
{
    if (!s_inited) {
        return Motor_GetCount();
    }

    return s_count;
}

/**
 * @brief 在线关节数。
 */
uint8_t Joint_OnlineCount(void)
{
    uint8_t n = 0u;

    for (uint8_t i = 0u; i < s_count; i++) {
        if (g_joint_list[i]->online != 0u) {
            n++;
        }
    }

    return n;
}

/* ============================================================
 *  五、收发
 * ============================================================ */

/**
 * @brief 只收：两路 CAN 反馈取空并解析。
 */
void Joint_Poll(void)
{
    Motor_Poll();
    Joint_SyncFeedback();
}

/**
 * @brief 只发：把关节指令下发给电机。
 * @param now_ms 当前时刻
 */
void Joint_Send(uint32_t now_ms)
{
    if (!s_inited) {
        Joint_Init();
    }

    Joint_PushCmd();
    Motor_Update(now_ms);
}

/**
 * @brief 一个完整周期：收 → 发 → 回填。
 * @param now_ms 当前时刻
 */
void Joint_Update(uint32_t now_ms)
{
    if (!s_inited) {
        Joint_Init();
    }

    Motor_Poll();      /* 1) 收 */
    Joint_PushCmd();   /* 2) 指令交给电机层 */
    Motor_Update(now_ms); /* 3) 健康检查 + 分频下发 */
    Joint_SyncFeedback(); /* 4) 回填反馈与状态 */
}
