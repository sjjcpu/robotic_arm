#ifndef DM_JOINT_H
#define DM_JOINT_H

#include <stdbool.h>
#include <stdint.h>

#include "motor.h"

/**
 * 关节默认阻尼 kd（N·m·s/rad），初始化/使能时写入。
 *
 *   0.00  完全自由，手能推动，没有任何阻力
 *   0.05  轻微阻尼（重力补偿测试推荐起步值）
 *   0.10  明显阻尼，手感"黏"
 *   0.50  很重，接近"锁住"
 *
 * @note 达妙 MIT 协议的 kd 上限是 5.0，别超过。
 * @note 只改这一个数，7 个关节全部生效；
 *       要让某个关节单独不同，运行时调 Joint_Damping(j, kd)。
 */
#define JOINT_DEFAULT_KD 0.10f
#ifdef __cplusplus
extern "C" {
#endif

/**
 * 关节（= 一台电机 + 它的 MIT 指令与反馈）。
 *
 * 上层只跟 joint 打交道，不需要知道 CAN 总线、帧格式、编码方式。
 * 每台电机在 K_CFG[] 里有一条配置，关节编号就是它的下标。
 */
typedef struct {
    /* ---- 身份（由 K_CFG[] 拷贝，只读） ---- */
    uint8_t num;       /**< 关节编号（0..MOTOR_NUM-1） */
    uint8_t bus;       /**< 挂在哪路 CAN：0 = CAN1(P7)，1 = CAN2(P8) */
    uint8_t can_id;    /**< 控制帧 ID（上位机里的 CAN ID） */
    uint8_t master_id; /**< 反馈帧 ID（上位机里的 Master ID / MST_ID） */

    /* ---- 指令（上层写） ---- */
    float target; /**< 目标位置 rad */
    float vel;    /**< 目标速度 rad/s */
    float kp;     /**< 位置刚度 0..500 */
    float kd;     /**< 阻尼 0..5 */
    float tor;    /**< 前馈力矩 N·m */

    /* ---- 反馈（驱动回填，只读） ---- */
    float pos;     /**< 实测位置 rad */
    float pos_vel; /**< 实测速度 rad/s */
    float pos_tor; /**< 实测力矩 N·m */

    /* ---- 状态（驱动回填，只读） ---- */
    uint8_t online; /**< 1 = 已使能且在收数据 */
    uint8_t fault;  /**< 驱动器故障码：0=失能 1=使能 8..E=故障 */
} joint_t;

/* ============================================================
 *  一、初始化
 * ============================================================ */

/**
 * @brief 初始化关节表。
 *
 * 把所有关节置为"零刚度 + 小阻尼"（不会发力），位置目标对齐电机
 * 当前实测位置。必须在 Motor_Init() 之后调用。
 */
void Joint_Init(void);

/* ============================================================
 *  二、使能 / 失能（按关节编号）
 * ============================================================ */

/**
 * @brief 使能指定关节。
 * @param j      关节编号（0..JOINT_NUM-1）
 * @param now_ms 当前时刻（HAL_GetTick()）
 * @retval true = 已下发使能帧
 * @note 要求该关节已收到过反馈，且位置指令会先对齐到当前实测位置。
 */
bool Joint_Enable(uint8_t j, uint32_t now_ms);

/**
 * @brief 失能指定关节（电机立刻松掉）。
 * @param j 关节编号
 */
void Joint_Disable(uint8_t j);

/**
 * @brief 全部使能：只使能回过话且无故障的关节。
 * @param now_ms 当前时刻
 * @retval 成功使能的关节数
 */
uint8_t Joint_EnableAll(uint32_t now_ms);

/** @brief 全部失能。 */
void Joint_DisableAll(void);

/**
 * @brief 全部重新使能（先失能、清故障，再使能），用于掉线/报错恢复。
 * @param now_ms 当前时刻
 * @retval 成功使能的关节数
 */
uint8_t Joint_RestartAll(uint32_t now_ms);

/**
 * @brief 尝试恢复单个掉线关节（清故障 + 重新使能）。
 * @param j      关节编号
 * @param now_ms 当前时刻
 * @retval true = 已恢复
 */
bool Joint_Recover(uint8_t j, uint32_t now_ms);

/* ============================================================
 *  三、下发指令（按关节编号）
 * ============================================================ */

/**
 * @brief 设置指定关节的 MIT 五元组（最通用）。
 * @param j   关节编号
 * @param pos 目标位置 rad
 * @param vel 目标速度 rad/s
 * @param kp  位置刚度 0..500
 * @param kd  阻尼 0..5
 * @param tor 前馈力矩 N·m
 * @note 只写指令，真正下发在 Joint_Update() / Joint_Send()。
 */
/**
 * @brief 把指定关节的当前位置设为 0 点（驱动器掉电保存）。
 *
 * 发送的是「保存位置零点」帧，驱动器把当前输出轴位置记为 0，
 * 同时把位置给定置 0。本地 target/pos 也跟着清 0。
 *
 * @param j 关节编号
 * @retval true = 命令已发出
 *
 * @note 映射为对称区间 [-PMAX, +PMAX]，置零后当前位置即 0 rad，
 *       正负方向都能走。建议在机械中位（或任意方便的姿态）置零。
 * @note 建议先 Joint_Disable(j) 再置零，避免置零瞬间位置突变。
 */
bool Joint_SetZero(uint8_t j);

/**
 * @brief 所有关节逐个置零。
 * @retval 实际发出置零命令的关节数
 */
uint8_t Joint_SetZeroAll(void);

/**
 * @brief 清除指定关节的驱动器故障（发 0xFB）。
 * @param j 关节编号
 * @retval true = 命令已发出
 */
bool Joint_ClearFault(uint8_t j);

/**
 * @brief 清除所有关节的故障。
 * @retval 实际发出清除命令的关节数
 */
uint8_t Joint_ClearFaultAll(void);

void Joint_SetMit(uint8_t j, float pos, float vel, float kp, float kd, float tor);

/**
 * @brief 只改目标位置，其它参数保持不变（位置控制最常用）。
 * @param j   关节编号
 * @param pos 目标位置 rad
 */
void Joint_SetPos(uint8_t j, float pos);

/**
 * @brief 只改目标速度（配合 kp=0 使用即为速度控制）。
 * @param j   关节编号
 * @param vel 目标速度 rad/s
 */
void Joint_SetVel(uint8_t j, float vel);

/**
 * @brief 设定刚度 / 阻尼。
 * @param j  关节编号
 * @param kp 刚度 0..500
 * @param kd 阻尼 0..5
 */
void Joint_SetGain(uint8_t j, float kp, float kd);

/**
 * @brief 设定前馈力矩。
 *
 * 力控用法：先 Joint_Release() 清掉 kp/kd，再设力矩。
 *
 * @param j   关节编号
 * @param tor 力矩 N·m
 */
void Joint_SetTorque(uint8_t j, float tor);

/**
 * @brief 只给阻尼（kp=0、tor=0）。
 *
 * 手感：手推有阻力、不回来。适合示教和手动摆位。
 *
 * @param j  关节编号
 * @param kd 阻尼 0..5
 */
void Joint_Damping(uint8_t j, float kd);

/**
 * @brief 完全松开（kp=0、kd=0、tor=0）。
 * @param j 关节编号
 */
void Joint_Release(uint8_t j);

/* ============================================================
 *  四、读取信息（按关节编号）
 * ============================================================ */

/**
 * @brief 取指定关节的完整数据（指令 + 反馈 + 状态）。
 * @param j 关节编号
 * @retval 只读指针；编号越界返回 NULL
 */
const joint_t *Joint_Get(uint8_t j);

/** @brief 取实测位置 rad；编号越界返回 0。 */
float Joint_GetPos(uint8_t j);

/** @brief 取实测速度 rad/s；编号越界返回 0。 */
float Joint_GetVel(uint8_t j);

/** @brief 取实测力矩 N·m；编号越界返回 0。 */
float Joint_GetTor(uint8_t j);

/** @brief 取目标位置 rad；编号越界返回 0。 */
float Joint_GetPosRef(uint8_t j);

/** @brief 取驱动器故障码（0=失能 1=使能 8..E=故障）。 */
uint8_t Joint_GetFault(uint8_t j);

/** @brief 指定关节是否已使能并在收数据。 */
bool Joint_IsOnline(uint8_t j);

/** @brief 关节总数（= K_CFG 表项数）。 */
uint8_t Joint_GetCount(void);

/** @brief 当前在线的关节数。 */
uint8_t Joint_OnlineCount(void);

/* ============================================================
 *  五、收发（周期调用）
 * ============================================================ */

/**
 * @brief 只收：把两路 CAN 的反馈取空并解析。
 */
void Joint_Poll(void);

/**
 * @brief 只发：把关节指令真正下发给电机（含健康检查与分频）。
 *
 * 内部会先做健康检查（掉线/报错则失能该关节），再按各自的
 * 周期下发。注意：不会读反馈，反馈由 Joint_Poll() 负责。
 *
 * @param now_ms 当前时刻
 */
void Joint_Send(uint32_t now_ms);

/**
 * @brief 一个完整周期：收 → 发 → 回填。
 *
 * 1 kHz 调用即可。等价于 Joint_Poll() + Joint_Send() + 状态回填。
 *
 * @param now_ms 当前时刻
 */
void Joint_Update(uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* DM_JOINT_H */
