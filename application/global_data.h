#ifndef DM_GLOBAL_DATA_H
#define DM_GLOBAL_DATA_H

#include <stdint.h>

#include "joint.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * 关节编号。
 *
 * 顺序必须与 device/motor/motor.c 里 K_CFG[] 的下标一一对应：
 *   0 → J1，1 → J2 …… 7 → 末端执行器。
 */
typedef enum {
    JOINT_J1 = 0, /**< 1 轴：底座回转 */
    JOINT_J2,     /**< 2 轴：大臂俯仰 */
    JOINT_J3,     /**< 3 轴：小臂俯仰 */
    JOINT_J4,     /**< 4 轴：腕部回转 */
    JOINT_J5,     /**< 5 轴：腕部俯仰 */
    JOINT_J6,     /**< 6 轴：腕部翻转 */
    JOINT_J7,     /**< 7 轴：末端自转 */
    JOINT_EE,     /**< 末端执行器（夹爪 / 旋转头） */
    JOINT_NUM     /**< 关节总数 = 8 */
} joint_id_t;

/* ============================================================
 *  7 个关节 + 末端执行器的结构体（指令 + 反馈，全局唯一实体）
 * ============================================================ */

extern joint_t g_joint_j1; /**< J1 底座回转  8009P  CAN1 ID1  PMAX 12.5   VMAX 45  TMAX 54 */
extern joint_t g_joint_j2; /**< J2 大臂俯仰  6248P  CAN2 ID1  PMAX 12.5   VMAX 20  TMAX 90 */
extern joint_t g_joint_j3; /**< J3 小臂俯仰  4340   CAN2 ID2  PMAX 12.5   VMAX 10  TMAX 28 */
extern joint_t g_joint_j4; /**< J4 腕部回转  4340   CAN2 ID3  PMAX 12.5   VMAX 30  TMAX 10 */
extern joint_t g_joint_j5; /**< J5 腕部俯仰  4310   CAN2 ID4  PMAX 12.5   VMAX 10  TMAX 28  */
extern joint_t g_joint_j6; /**< J6 腕部翻转  4310   CAN2 ID5  PMAX 12.5   VMAX 10  TMAX 28  */
extern joint_t g_joint_j7; /**< J7 末端自转  4310   CAN2 ID6  PMAX 12.5   VMAX 10  TMAX 28  */
extern joint_t g_joint_ee; /**< 末端执行器   4310   CAN2 ID7  PMAX 12.5   VMAX 10  TMAX 28  */

/**
 * 关节指针表，按 JOINT_* 顺序排列。
 *
 * 用来"按编号循环"，例如 Joint_Update() 里批量下发：
 *   g_joint_list[i] 就是第 i 号关节。
 * 具名变量和这张表指向同一批对象，改哪个都一样。
 */
extern joint_t *const g_joint_list[JOINT_NUM];

/* ============================================================
 *  运行状态（motor_task 写，其它任务只读）
 * ============================================================ */

typedef struct {
    volatile uint8_t online_count;   /**< 当前在线的关节数 */
    volatile uint8_t system_running; /**< 1 = 已进入 1 kHz 主循环 */
    volatile uint32_t loop_tick;     /**< 主循环计数，判断任务是否活着 */
} global_data_t;

extern global_data_t g_global;

#ifdef __cplusplus
}
#endif

#endif /* DM_GLOBAL_DATA_H */
