/**
 * @file  global_data.c
 * @brief 7 个关节 + 末端执行器的结构体实例 + 运行状态
 *
 * 每个关节一个独立的 joint_t，全局只有这一份。
 * 指令由 Joint_Set*() 写入，反馈由 Joint_Update() 回填。
 */
#include "global_data.h"
#include"../device/joint/joint.h"
/* ============================================================
 *  7 个关节 + 末端执行器的结构体定义
 *
 *  字段含义（见 device/joint/joint.h）：
 *    target / vel / kp / kd / tor  —— 指令（可写）
 *    pos / pos_vel / pos_tor       —— 反馈（只读）
 *    online / fault                —— 状态（只读）
 *
 *  默认值（安全状态）：
 *    kp = 0     不发力，电机不会突然冲向目标
 *    kd = 0.5   一点阻尼，手推时有点"黏"的手感
 *    tor = 0    无前馈力矩
 *    target = 0 上电后由 Joint_Init() 对齐到实测位置
 * ============================================================ */

/** 关节的默认初始值（定义时静态初始化） */
#define JOINT_DEFAULT_INIT(id_)                                                          \
    {                                                                                    \
        .num = (id_), .bus = 0u, .can_id = 0u, .master_id = 0u,                           \
        .target = 0.0f, .vel = 0.0f, .kp = 0.0f, .kd = 0.0f, .tor = 0.0f,                \
        .pos = 0.0f, .pos_vel = 0.0f, .pos_tor = 0.0f, .online = 0u, .fault = 0u          \
    }

/** J1 底座回转：8009P，CAN1，CAN ID 1，MST 0x11，PMAX 12.5 / VMAX 45 / TMAX 54 */
joint_t g_joint_j1 = JOINT_DEFAULT_INIT(JOINT_J1);

/** J2 大臂俯仰：6248P，CAN2，CAN ID 1，MST 0x11，PMAX 12.5 / VMAX 20 / TMAX 90 */
joint_t g_joint_j2 = JOINT_DEFAULT_INIT(JOINT_J2);

/** J3 小臂俯仰：4340，CAN2，CAN ID 2，MST 0x12，PMAX 12.5 / VMAX 10 / TMAX 28 */
joint_t g_joint_j3 = JOINT_DEFAULT_INIT(JOINT_J3);

/** J4 腕部回转：4340，CAN2，CAN ID 3，MST 0x13，PMAX 12.5 / VMAX 30 / TMAX 10 */
joint_t g_joint_j4 = JOINT_DEFAULT_INIT(JOINT_J4);

/** J5 腕部俯仰：4310，CAN2，CAN ID 4，MST 0x14，PMAX 12.566 / VMAX 100 / TMAX 5 */
joint_t g_joint_j5 = JOINT_DEFAULT_INIT(JOINT_J5);

/** J6 腕部翻转：4310，CAN2，CAN ID 5，MST 0x15，PMAX 12.566 / VMAX 100 / TMAX 5 */
joint_t g_joint_j6 = JOINT_DEFAULT_INIT(JOINT_J6);

/** J7 末端自转：4310，CAN2，CAN ID 6，MST 0x16，PMAX 12.566 / VMAX 100 / TMAX 5 */
joint_t g_joint_j7 = JOINT_DEFAULT_INIT(JOINT_J7);

/** 末端执行器：4310，CAN2，CAN ID 7，MST 0x17，PMAX 12.566 / VMAX 100 / TMAX 5 */
joint_t g_joint_ee = JOINT_DEFAULT_INIT(JOINT_EE);

/** 按 JOINT_* 顺序排列的指针表（与上面 8 个变量指向同一批对象） */
joint_t *const g_joint_list[JOINT_NUM] = {
    &g_joint_j1, /**< [0] J1 */
    &g_joint_j2, /**< [1] J2 */
    &g_joint_j3, /**< [2] J3 */
    &g_joint_j4, /**< [3] J4 */
    &g_joint_j5, /**< [4] J5 */
    &g_joint_j6, /**< [5] J6 */
    &g_joint_j7, /**< [6] J7 */
    &g_joint_ee, /**< [7] 末端执行器 */
};

/** 全局运行状态 */
global_data_t g_global;
