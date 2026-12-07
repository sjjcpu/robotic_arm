#ifndef DM_MOTOR_H
#define DM_MOTOR_H

#include <stdbool.h>
#include <stdint.h>

#include "can.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * 本工程管理的电机数量。
 *
 * 必须与 device/motor/motor.c 里 K_CFG[] 的**表项数完全一致**：
 *   少写 → 多余的电机发不出去；
 *   多写 → 末尾几项是"全 0 的幽灵电机"，会在总线 1 上往 CAN ID 0 发帧。
 *
 * 当前自定义控制器：7 台（J1/J2 = 4310，J3~J7 = 3507）。
 * 以后要加末端执行器，把它改成 8，并在 K_CFG[]、JOINT_* 枚举、
 * g_joint_* 定义、g_joint_list[] 四处同步增加。
 */
#define MOTOR_NUM 8u

/* 协议固定的刚度/阻尼映射上限，与型号无关 */
#define MOTOR_KP_MAX 500.0f
#define MOTOR_KD_MAX 5.0f

/** 默认反馈超时：超过这个时间没收到帧就判掉线 */
/**
 * 掉线判定开关。
 *
 * 1 = 超时没反馈就判 FAULT 并下发失能
 * 0 = 不判掉线（电机层照常按周期发帧，界面用在线位图看谁没响应）
 *
 * 调试/上位机控制时建议 0：避免掉线判定把电机反复失能、日志刷屏。
 */
#define MOTOR_FAULT_DETECT_ENABLE 0

#define MOTOR_RX_TIMEOUT_MS 100u

/** 使能后的保护宽限期：这段时间内不因 fault!=1 判故障（旧反馈还没刷新） */
#define MOTOR_RUN_GRACE_MS 800u

/**
 * 位置映射区间：**每台电机各自对称**，即 [-pos_max, +pos_max]。
 *
 * 与达妙驱动器默认约定一致（PMAX 定义了正负各一侧的行程），
 * 所以置零后当前位置就是 0 rad，正负方向都能走，不会偏移。
 *
 * ⚠ 必须与驱动器里的 PMAX 设置一致，否则所有位置都会被等比例缩放。
 */

typedef enum {
    MOTOR_STATE_IDLE = 0, /**< 未使能 */
    MOTOR_STATE_READY,    /**< 收到过反馈，可以安全使能 */
    MOTOR_STATE_RUN,      /**< 已使能 */
    MOTOR_STATE_FAULT,    /**< 掉线/报错，已下发失能，需清除 */
} motor_state_t;

/**
 * 单台电机的静态配置（在 motor.c 的 K_CFG[] 里按实际电机填写）。
 *
 * pos_max / vel_max / tor_max 必须与上位机里读到的 PMAX / VMAX / TMAX 一致，
 * 否则位置、速度、力矩的数值会被等比例缩放。
 */
typedef struct {
    can_bus_t bus;  /**< 挂在哪一路 CAN：CAN_BUS_1(P7) / CAN_BUS_2(P8) */
    uint8_t can_id; /**< 控制帧 ID（即上位机里的 CAN ID） */
    uint8_t rsp_id; /**< 反馈帧 ID（即上位机里的 Master ID）；0 = 接受任意 */

    float pos_max; /**< rad   —— 位置映射上限 */
    float vel_max; /**< rad/s —— 速度映射半幅 */
    float tor_max; /**< N·m   —— 力矩映射半幅 */

    uint16_t period_ms; /**< 发送周期：1=1kHz，2=500Hz，4=250Hz（降负载用） */
} motor_cfg_t;

/** 一台电机的运行时状态 */
typedef struct {
    /* 身份（由 K_CFG 拷贝） */
    can_bus_t bus;
    uint8_t can_id;
    uint8_t rsp_id;
    float pos_max;
    float vel_max;
    float tor_max;
    uint16_t period_ms;

    /* 反馈 */
    float pos;
    float vel;
    float tor;
    uint8_t fault; /**< 0=失能 1=使能 8..E=故障 */
    uint8_t temp_mos;
    uint8_t temp_coil;
    uint32_t rx_count;
    uint32_t last_rx_ms;

    /* 控制 */
    motor_state_t state;
    float cmd_pos;
    float cmd_vel;
    float cmd_kp;
    float cmd_kd;
    float cmd_tor;

    uint32_t run_start_ms;  /**< 进入 RUN 的时刻（保护宽限期用） */
    uint32_t last_send_ms;  /**< 上次下发命令的时刻（分频用） */
} motor_t;

/* ---- 供电 ---- */

/**
 * 可控电源的位掩码，可单独控制，也可组合。
 *
 *   MOTOR_POWER_OUT1 -> PC14，电机口 P7 的 24V（对应 CAN1）
 *   MOTOR_POWER_OUT2 -> PC13，电机口 P8 的 24V（对应 CAN2）
 *   MOTOR_POWER_5V   -> PC15，5V 外设电源（CAN 收发器等）
 */
typedef enum {
    MOTOR_POWER_OUT1 = 0x01u,
    MOTOR_POWER_OUT2 = 0x02u,
    MOTOR_POWER_5V   = 0x04u,
    MOTOR_POWER_ALL  = 0x07u,
} motor_power_t;

void Motor_PowerSet(uint32_t mask, bool on);
bool Motor_PowerGet(uint32_t mask);
void Motor_PowerOn(void);  /**< 两个电机口 + 5V 全开 */
void Motor_PowerOff(void); /**< 全断 */
bool Motor_PowerIsOn(void);

/* ---- 初始化与轮询 ---- */

/**
 * @brief 初始化：启动用到的 CAN 总线，把 K_CFG[] 拷进运行时对象（不使能）。
 * @note 总线只在第一次被用到时 can_init，重复调用安全。
 */
void Motor_Init(void);

/** @brief 把两路接收队列都取空，按 bus 分发给各电机（1 kHz 调用）。 */
void Motor_Poll(void);

/**
 * @brief "敲门"：达妙电机收帧才回帧，主动发零刚度帧探活。
 * @param now_ms 起始时刻，最多等 1 秒
 * @note 收不到 ACK（TEC>96）或全部应答后立即返回。
 */
void Motor_Probe(uint32_t now_ms);

/* ---- 调试用计数器（只读，重启清零） ---- */

/** 每台进入 FAULT 的次数（收帧超时或故障位不对） */
extern volatile uint32_t g_motor_fault_cnt[MOTOR_NUM];

/** 每台 CAN 发送失败的次数（TX 队列满/总线异常） */
extern volatile uint32_t g_motor_send_fail[MOTOR_NUM];

/** @brief 一键上电 + 初始化 + 敲门 + 使能所有在线电机。 */
void Motor_SystemInit(void);

/* ---- 逐台控制 ---- */

/** @brief 使能某台：要求已收到反馈；位置指令对齐当前实测位置。 */
bool Motor_Enable(uint8_t idx, uint32_t now_ms);

/**
 * @brief 全部使能：只使能回过话且无故障的电机。
 * @param now_ms 当前时刻
 * @retval 实际成功使能的台数
 */
uint8_t Motor_EnableAll(uint32_t now_ms);

/**
 * @brief 全部重新使能（先失能、清故障，再使能），用于故障恢复。
 * @param now_ms 当前时刻
 * @retval 实际成功使能的台数
 */
uint8_t Motor_RestartAll(uint32_t now_ms);

/**
 * @brief 尝试恢复一台掉线/故障的电机（清故障 → 重新使能）。
 *
 * 与 Motor_RestartAll 的区别：**只动这一台**，不阻塞、不影响其他电机。
 * 适合在任务循环里周期性调用（例如每 500 ms 扫一遍掉线的）。
 *
 * @param idx    电机编号
 * @param now_ms 当前时刻
 * @retval true = 已重新下发使能帧并进入 RUN
 * @note 如果驱动器真的不在线，这次调用不会成功，下次再试即可。
 */
bool Motor_Recover(uint8_t idx, uint32_t now_ms);

/** @brief 失能某台。 */
void Motor_Disable(uint8_t idx);

/** @brief 全部失能。 */
void Motor_DisableAll(void);

/**
 * @brief 设定某台的 MIT 五元组，下一拍 Motor_Update() 发出去。
 * @param idx 0..MOTOR_NUM-1
 * @param pos 目标位置 rad
 * @param vel 目标速度 rad/s
 * @param kp  位置刚度 0..500
 * @param kd  阻尼 0..5
 * @param tor 前馈力矩 N·m
 */
/**
 * @brief 把某台的当前位置设为 0 点（驱动器掉电保存）。
 *
 * 发的是 0xFE「保存位置零点」帧：驱动器把**当前输出轴位置**记为 0，
 * 同时把位置给定值置 0。
 *
 * @param idx 电机编号
 * @retval true = 命令已发出（不代表驱动器已执行完）
 *
 * @note 映射为对称区间 [-PMAX, +PMAX]（与达妙驱动器默认一致），
 *       置零后当前位置即 0 rad，正负方向都能走。
 * @note 建议先把该关节失能（Motor_Disable）再置零，避免置零瞬间
 *       位置指令突变导致电机动作。
 */
bool Motor_SetZero(uint8_t idx);

/**
 * @brief 所有在线电机逐个置零。
 * @retval 实际发出置零命令的台数
 */
uint8_t Motor_SetZeroAll(void);

/**
 * @brief 清除某台的驱动器故障（发 0xFB）。
 * @param idx 电机编号
 * @retval true = 命令已发出
 */
bool Motor_ClearFault(uint8_t idx);

/**
 * @brief 清除所有电机的故障。
 * @retval 实际发出清除命令的台数
 */
uint8_t Motor_ClearFaultAll(void);

void Motor_SetMit(uint8_t idx, float pos, float vel, float kp, float kd, float tor);

/** @brief 周期更新：逐台健康检查 + 按各自周期下发（1 kHz 调用）。 */
void Motor_Update(uint32_t now_ms);

/** @brief 某台是否处于使能运行态。 */
bool Motor_IsOnline(uint8_t idx);

/** @brief 读取某台对象（只读指针，越界返回 0）。 */
const motor_t *Motor_Get(uint8_t idx);

/** @brief 本工程配置的电机数量（= MOTOR_NUM）。 */
uint8_t Motor_GetCount(void);

#ifdef __cplusplus
}
#endif

#endif /* DM_MOTOR_H */
