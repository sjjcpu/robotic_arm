/**
 * @file  motor.c
 * @brief 多台达妙电机的 MIT 控制（双总线 + 分级发送）
 *
 * 分层：依赖 bsp/can（收发）、bsp/LED（状态灯）、device/telemetry（提示），
 *       不含任何"机械臂/关节"概念——只认"第几台电机"。
 *
 * 协议（所有 DM 型号通用，8 字节，帧 ID = can_id）：
 *   D0 pos[15:8]  D1 pos[7:0]
 *   D2 vel[11:4]  D3 vel[3:0] + kp[11:8]
 *   D4 kp[7:0]    D5 kd[11:4]
 *   D6 kd[3:0] + torque[11:8]  D7 torque[7:0]
 *
 * 反馈（帧 ID = rsp_id）：
 *   D0 地址低4位 + 故障高4位；D1D2 pos；D3D4 vel+torque高位；D5 torque低8位；D6/D7 温度
 *
 * 达妙电机是问询式的：每发一帧控制命令，它才回一帧状态。
 */
#include "motor.h"

#include "LED.h"
#include "cmsis_os2.h"
#include "main.h"
#include "telemetry.h"

/* 状态命令 */
#define MOTOR_CMD_ENABLE      0xFCu
#define MOTOR_CMD_DISABLE     0xFDu
#define MOTOR_CMD_SET_ZERO    0xFEu
#define MOTOR_CMD_CLEAR_FAULT 0xFBu

/* 板级电源：两路电机输出 + 5V 外设电源 */
/** 本工程只用一个电机口（P7）：上电时打开哪几路电源 */
#define MOTOR_POWER_MASK ((uint32_t)MOTOR_POWER_ALL)

#define MOTOR_POWER_OUT1_PIN POWER_OUT1_EN_Pin
#define MOTOR_POWER_OUT2_PIN POWER_OUT2_EN_Pin
#define MOTOR_POWER_5V_PIN   POWER_5V_EN_Pin

/** 状态灯亮度（0..255，太亮刺眼） */
#define MOTOR_LED_DIM 32u

/**
 * ================= 电机配置表 =================
 *
 * 按实际接线填写，顺序即电机编号（Motor_SetMit(0) 对应第 0 项）。
 *
 *   bus       : CAN_BUS_1 = P7 电机口 / CAN_BUS_2 = P8 电机口
 *   can_id    : 上位机里的 CAN ID
 *   rsp_id    : 上位机里的 Master ID（0 表示接受任意帧 ID）
 *   pos/vel/tor_max : 必须与上位机读到的 PMAX / VMAX / TMAX 完全一致
 *   period_ms : 发送周期，1=1kHz / 2=500Hz / 4=250Hz
 *
 * ⚠ 每帧 8 字节，一条总线 1 Mbps 大约能跑 8000 帧/秒，
 *   而每台电机每周期要占 2 帧（命令+反馈），所以别把所有电机都设成 1 ms。
 *
 * 下面按"大关节快、小关节慢"的分配填写（数值为参考，请用实测值替换）：
 */
static const motor_cfg_t K_CFG[MOTOR_NUM] = {
    /*  总线         CAN_ID  MST_ID   PMAX      VMAX     TMAX   周期ms */
    { CAN_BUS_1, 1u, 0x11u, 12.500f,  45.0f,  54.0f, 2u }, /* J1 8009P */
    { CAN_BUS_2, 1u, 0x11u, 12.500f,  20.0f,  90.0f, 2u }, /* J2 6248P */
    { CAN_BUS_2, 2u, 0x12u, 12.500f,  10.0f,  28.0f, 2u }, /* J3 实测 ID 0x2 / 12.5 10 28 */
    { CAN_BUS_2, 3u, 0x13u, 12.500f,  30.0f,  10.0f, 2u }, /* J4 ID 0x3，参数待实测 */
    { CAN_BUS_2, 4u, 0x14u, 12.500f,  10.0f,  28.0f, 4u }, /* J5 实测 PMAX 12.5 VMAX 10 TMAX 28 */
    { CAN_BUS_2, 5u, 0x15u, 12.500f,  10.0f,  28.0f, 4u }, /* J6 实测 PMAX 12.5 VMAX 10 TMAX 28 */
    { CAN_BUS_2, 6u, 0x16u, 12.500f,  10.0f,  28.0f, 4u }, /* J7 ID 0x6，参数待实测确认 */
    { CAN_BUS_2, 7u, 0x17u, 12.500f,  10.0f,  28.0f, 4u }, /* EE 实测 ID 0x7 / 12.5 10 28 */
};

static motor_t s_motor[MOTOR_NUM];

/** 进入 FAULT 的次数 */
volatile uint32_t g_motor_fault_cnt[MOTOR_NUM];

/** CAN 发送失败次数 */
volatile uint32_t g_motor_send_fail[MOTOR_NUM];

/** 各总线是否已初始化 */
static bool s_bus_ready[CAN_BUS_COUNT] = {false, false};

/** 已装载配置 */
static bool s_inited = false;

/** 故障提示只打一次 */
static bool s_fault_reported[MOTOR_NUM];

/** 驱动器报告"失能"的起始时刻（0 = 没失能），用于自动重新使能 */
static uint32_t s_disabled_since[MOTOR_NUM];

/* ---- 调试：抓取每台电机最后一帧原始数据 ---- */
volatile uint8_t  g_raw_dbg[MOTOR_NUM][8];
volatile uint32_t g_raw_id[MOTOR_NUM];
volatile uint32_t g_raw_bus[MOTOR_NUM];

/* ================= 供电 ================= */

void Motor_PowerSet(uint32_t mask, bool on)
{
    const GPIO_PinState level = on ? GPIO_PIN_SET : GPIO_PIN_RESET;

    if ((mask & (uint32_t)MOTOR_POWER_OUT1) != 0u) {
        HAL_GPIO_WritePin(POWER_OUT1_EN_GPIO_Port, MOTOR_POWER_OUT1_PIN, level);
    }
    if ((mask & (uint32_t)MOTOR_POWER_OUT2) != 0u) {
        HAL_GPIO_WritePin(POWER_OUT2_EN_GPIO_Port, MOTOR_POWER_OUT2_PIN, level);
    }
    if ((mask & (uint32_t)MOTOR_POWER_5V) != 0u) {
        HAL_GPIO_WritePin(POWER_5V_EN_GPIO_Port, MOTOR_POWER_5V_PIN, level);
    }
}

bool Motor_PowerGet(uint32_t mask)
{
    if ((mask & (uint32_t)MOTOR_POWER_OUT1) != 0u) {
        if (HAL_GPIO_ReadPin(POWER_OUT1_EN_GPIO_Port, MOTOR_POWER_OUT1_PIN) == GPIO_PIN_RESET) {
            return false;
        }
    }
    if ((mask & (uint32_t)MOTOR_POWER_OUT2) != 0u) {
        if (HAL_GPIO_ReadPin(POWER_OUT2_EN_GPIO_Port, MOTOR_POWER_OUT2_PIN) == GPIO_PIN_RESET) {
            return false;
        }
    }
    if ((mask & (uint32_t)MOTOR_POWER_5V) != 0u) {
        if (HAL_GPIO_ReadPin(POWER_5V_EN_GPIO_Port, MOTOR_POWER_5V_PIN) == GPIO_PIN_RESET) {
            return false;
        }
    }

    return true;
}

/** @brief 两个电机口 + 5V 全部打开。 */
void Motor_PowerOn(void)
{
    Motor_PowerSet(MOTOR_POWER_MASK, true);
}

/** @brief 全部断电。 */
void Motor_PowerOff(void)
{
    Motor_PowerSet(MOTOR_POWER_MASK, false);
}

/** @brief 两个电机口是否都已上电（不含 5V）。 */
bool Motor_PowerIsOn(void)
{
    return Motor_PowerGet(MOTOR_POWER_MASK);
}

/* ================= 协议 ================= */

/**
 * @brief 浮点转定点（线性映射 + 限幅）。
 * @param x     要转换的物理量
 * @param x_min 映射下限（对应 0）
 * @param x_max 映射上限（对应 2^bits-1）
 * @param bits  目标位宽
 * @retval 定点原始值；越界先夹到 [x_min, x_max]
 */
static uint16_t Motor_F2U(float x, float x_min, float x_max, uint8_t bits)
{
    const float scale = (float)((1u << bits) - 1u);

    if (x < x_min) {
        x = x_min;
    } else if (x > x_max) {
        x = x_max;
    }

    return (uint16_t)((x - x_min) * scale / (x_max - x_min));
}

/**
 * @brief 定点转浮点。
 * @param raw   原始值
 * @param x_min 映射下限
 * @param x_max 映射上限
 * @param bits  位宽
 * @retval 物理量
 */
static float Motor_U2F(uint16_t raw, float x_min, float x_max, uint8_t bits)
{
    const float scale = (float)((1u << bits) - 1u);

    return ((float)raw) * (x_max - x_min) / scale + x_min;
}

/**
 * @brief 给某台发状态命令帧。
 * @param idx 电机编号
 * @param cmd 0xFC 使能 / 0xFD 失能 / 0xFE 置零 / 0xFB 清错
 */
static bool Motor_SendCmd(uint8_t idx, uint8_t cmd)
{
    const motor_t *m = &s_motor[idx];
    const uint8_t d[8] = {0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, 0xFFu, cmd};

    return can_send(m->bus, m->can_id, d, 8u);
}

/**
 * @brief 给某台发一帧 MIT 命令。
 * @param idx 电机编号
 * @param pos/vel/kp/kd/tor 五元组
 */
static bool Motor_SendMitRaw(const motor_t *m, float pos, float vel, float kp, float kd, float tor)
{
    uint8_t d[8];
    const uint16_t pos_u = Motor_F2U(pos, -m->pos_max, m->pos_max, 16u);
    const uint16_t vel_u = Motor_F2U(vel, -m->vel_max, m->vel_max, 12u);
    const uint16_t kp_u = Motor_F2U(kp, 0.0f, MOTOR_KP_MAX, 12u);
    const uint16_t kd_u = Motor_F2U(kd, 0.0f, MOTOR_KD_MAX, 12u);
    const uint16_t tor_u = Motor_F2U(tor, -m->tor_max, m->tor_max, 12u);

    d[0] = (uint8_t)(pos_u >> 8);
    d[1] = (uint8_t)(pos_u & 0xFFu);
    d[2] = (uint8_t)(vel_u >> 4);
    d[3] = (uint8_t)(((vel_u & 0x0Fu) << 4) | (kp_u >> 8));
    d[4] = (uint8_t)(kp_u & 0xFFu);
    d[5] = (uint8_t)(kd_u >> 4);
    d[6] = (uint8_t)(((kd_u & 0x0Fu) << 4) | (tor_u >> 8));
    d[7] = (uint8_t)(tor_u & 0xFFu);

    return can_send(m->bus, m->can_id, d, 8u);
}

/**
 * @brief 解析一帧反馈，命中则刷新对应电机状态。
 * @param bus  该帧来自哪一路 CAN（必须按总线过滤，否则两条总线上
 *             同 CAN_ID 的电机（例如 J1 在 CAN1、J2 在 CAN2 都用 ID 1）
 *             会互相串数据）
 * @param id   帧 ID
 * @param data 8 字节数据
 * @param len  数据长度
 */
static void Motor_OnFrame(uint8_t bus, uint32_t id, const uint8_t *data, uint8_t len)
{
    uint16_t pos_u;
    uint16_t vel_u;
    uint16_t tor_u;

    if ((data == 0) || (len < 8u)) {
        return;
    }

    for (uint8_t i = 0u; i < MOTOR_NUM; i++) {
        motor_t *m = &s_motor[i];

        if ((uint8_t)m->bus != bus) {
            continue; /* 不是这条总线上的电机 */
        }

        /* rsp_id 为 0 表示接受任意帧 ID，只靠 D0 低 4 位区分 */
        if ((m->rsp_id != 0u) && ((id & 0xFFu) != (uint32_t)m->rsp_id)) {
            continue;
        }

        if ((data[0] & 0x0Fu) != (uint8_t)(m->can_id & 0x0Fu)) {
            continue;
        }

        /* 记录原始帧（调试用） */
      for (uint8_t b = 0u; b < 8u; b++) {
          g_raw_dbg[i][b] = data[b];
      }
      g_raw_id[i] = id;
      g_raw_bus[i] = bus;

      pos_u = (uint16_t)(((uint16_t)data[1] << 8) | data[2]);
        vel_u = (uint16_t)(((uint16_t)data[3] << 4) | (data[4] >> 4));
        tor_u = (uint16_t)((((uint16_t)data[4] & 0x0Fu) << 8) | data[5]);

        m->pos = Motor_U2F(pos_u, -m->pos_max, m->pos_max, 16u);
        m->vel = Motor_U2F(vel_u, -m->vel_max, m->vel_max, 12u);
        m->tor = Motor_U2F(tor_u, -m->tor_max, m->tor_max, 12u);
        m->fault = (uint8_t)(data[0] >> 4);
        m->temp_mos = data[6];
        m->temp_coil = data[7];
        m->rx_count++;
        m->last_rx_ms = HAL_GetTick();
        return;
    }
}

/* ================= 初始化与轮询 ================= */

/**
 * @brief 初始化：启动用到的总线，把配置表拷进运行时对象（不使能）。
 * @note 可重复调用；总线只在第一次用到时 can_init。
 */
void Motor_Init(void)
{
    if (s_inited) {
        return;
    }

    for (uint8_t i = 0u; i < MOTOR_NUM; i++) {
        motor_t *m = &s_motor[i];
        const motor_cfg_t *c = &K_CFG[i];

        m->bus = c->bus;
        m->can_id = c->can_id;
        m->rsp_id = c->rsp_id;
        m->pos_max = c->pos_max;
        m->vel_max = c->vel_max;
        m->tor_max = c->tor_max;
        m->period_ms = (c->period_ms == 0u) ? 1u : c->period_ms;

        m->state = MOTOR_STATE_IDLE;
        m->pos = 0.0f;
        m->vel = 0.0f;
        m->tor = 0.0f;
        m->fault = 0u;
        m->rx_count = 0u;
        m->last_rx_ms = 0u;
        m->last_send_ms = 0u;
        m->run_start_ms = 0u;
        m->cmd_pos = 0.0f;
        m->cmd_vel = 0.0f;
        m->cmd_kp = 0.0f;
        m->cmd_kd = 0.0f;
        m->cmd_tor = 0.0f;

        s_fault_reported[i] = false;

        /* 只在第一次用到某条总线时启动它 */
        if (!s_bus_ready[m->bus] && (m->bus < CAN_BUS_COUNT)) {
            can_init(m->bus);
            s_bus_ready[m->bus] = true;
        }
    }

    s_inited = true;
}

/**
 * @brief 把两路接收队列都取空并分发。
 */
void Motor_Poll(void)
{
    can_frame_t f;

    for (uint8_t b = 0u; b < (uint8_t)CAN_BUS_COUNT; b++) {
        if (!s_bus_ready[b]) {
            continue;
        }
        while (can_receive((can_bus_t)b, &f)) {
            Motor_OnFrame(b, f.id, f.data, f.len);
        }
    }
}

/**
 * @brief "敲门"：逐台发零刚度帧探活。
 * @param now_ms 起始时刻
 */
void Motor_Probe(uint32_t now_ms)
{
    const uint32_t t0 = now_ms;

    while ((HAL_GetTick() - t0) < 1000u) {
        uint8_t answered = 0u;

        /* 零刚度帧：不发力，只为换一帧反馈 */
        for (uint8_t i = 0u; i < MOTOR_NUM; i++) {
            (void)Motor_SendMitRaw(&s_motor[i], 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
        }

        HAL_Delay(5);
        Motor_Poll();

        for (uint8_t i = 0u; i < MOTOR_NUM; i++) {
            if (s_motor[i].rx_count > 0u) {
                answered++;
            }
        }

        if (answered == MOTOR_NUM) {
            break; /* 全应答了 */
        }

        /* 任意一路总线没人 ACK 就别再敲，避免进 bus-off */
        if ((can_tx_error_count(CAN_BUS_1) > 96u) && (can_tx_error_count(CAN_BUS_2) > 96u)) {
            break;
        }
    }
}

/**
 * @brief 一键上电 + 初始化 + 敲门 + 使能所有在线电机。
 */
void Motor_SystemInit(void)
{
    uint8_t enabled = 0u;

    Motor_PowerOn();
    LED_init();
    Motor_Init();

    Motor_Probe(HAL_GetTick());

    for (uint8_t i = 0u; i < MOTOR_NUM; i++) {
        motor_t *m = &s_motor[i];

        /* 默认指令：零刚度 + 阻尼，上电不会被电机拽动 */
        m->cmd_pos = m->pos;
        m->cmd_vel = 0.0f;
        m->cmd_kp = 0.0f;
        m->cmd_kd = 0.0f;
        m->cmd_tor = 0.0f;

        if ((m->rx_count > 0u) && (m->fault == 0u)) {
            if (Motor_Enable(i, HAL_GetTick())) {
                enabled++;
            }
        }
    }

    if (enabled > 0u) {
        LED_set_color(0u, MOTOR_LED_DIM, 0u); /* 绿：有电机在线 */
        Telemetry_Print("motors enabled");
    } else {
        LED_set_color(MOTOR_LED_DIM, 0u, 0u); /* 红：一台都没应答 */
        Telemetry_Print("no motor online");
    }
}

/* ================= 控制 ================= */

/**
 * @brief 使能某台电机。
 * @param idx    电机编号
 * @param now_ms 当前时刻
 * @retval true = 已下发使能帧并进入 RUN
 */
bool Motor_Enable(uint8_t idx, uint32_t now_ms)
{
    motor_t *m;

    if (idx >= MOTOR_NUM) {
        return false;
    }

    m = &s_motor[idx];

    if (m->rx_count == 0u) {
        return false; /* 没反馈不许使能 */
    }

    /* 位置指令对齐当前位置，杜绝使能瞬间的阶跃 */
    m->cmd_pos = m->pos;
    m->cmd_vel = 0.0f;
    m->cmd_tor = 0.0f;

    if (!Motor_SendCmd(idx, MOTOR_CMD_ENABLE)) {
        return false;
    }

    m->state = MOTOR_STATE_RUN;
    m->last_rx_ms = now_ms;
    m->last_send_ms = now_ms;
    m->run_start_ms = now_ms;

    return true;
}

/**
 * @brief 失能某台。
 * @param idx 电机编号
 */
void Motor_Disable(uint8_t idx)
{
    if (idx >= MOTOR_NUM) {
        return;
    }

    if (s_motor[idx].state == MOTOR_STATE_RUN) {
        (void)Motor_SendCmd(idx, MOTOR_CMD_DISABLE);
    }

    s_motor[idx].state = MOTOR_STATE_IDLE;
}

/**
 * @brief 全部失能。
 */
void Motor_DisableAll(void)
{
    for (uint8_t i = 0u; i < MOTOR_NUM; i++) {
        Motor_Disable(i);
    }
}

/**
 * @brief 全部使能：只使能回过话且无故障的电机。
 *
 * 每台在使能前会把位置指令对齐到当前实测位置（避免阶跃），
 * 并给一个只带阻尼、不带刚度的初始指令（电机保持"软"）。
 *
 * @param now_ms 当前时刻
 * @retval 实际成功使能的台数
 */
uint8_t Motor_EnableAll(uint32_t now_ms)
{
    uint8_t ok = 0u;

    for (uint8_t i = 0u; i < MOTOR_NUM; i++) {
        motor_t *m = &s_motor[i];

        /* 跳过规则：
           · 没反馈（rx_count = 0）        → 不能使能
           · 真故障（ERR = 2~D）           → 先清故障
           · 已使能且健康（RUN 且 ERR=1）  → 不用重复发
           注意：state 是 RUN 但 ERR=0（驱动器自己失能了）→ 要重新使能 */
        if ((m->rx_count == 0u) ||
            ((m->fault != 0u) && (m->fault != 1u)) ||
            ((m->state == MOTOR_STATE_RUN) && (m->fault == 1u))) {
              continue;
          }
        m->cmd_kp = 0.0f;
        m->cmd_kd = 0.0f;
        m->cmd_tor = 0.0f;

        if (Motor_Enable(i, now_ms)) {
            ok++;
        }
    }

    return ok;
}

/**
 * @brief 全部重新使能（先失能再使能），用于故障后恢复。
 * @param now_ms 当前时刻
 * @retval 实际成功使能的台数
 */
uint8_t Motor_RestartAll(uint32_t now_ms)
{
    Motor_DisableAll();
    osDelay(20u);

    /* 清故障标记，允许重试 */
    for (uint8_t i = 0u; i < MOTOR_NUM; i++) {
        s_motor[i].state = MOTOR_STATE_IDLE;
        s_fault_reported[i] = false;
    }

    return Motor_EnableAll(now_ms);
}

/**
 * @brief 尝试恢复一台掉线/故障的电机。
 */
bool Motor_Recover(uint8_t idx, uint32_t now_ms)
{
    motor_t *m;

    if (idx >= MOTOR_NUM) {
        return false;
    }

    m = &s_motor[idx];

    /* 允许重试：把状态拉回 IDLE，清掉"已报过故障"的标记 */
    m->state = MOTOR_STATE_IDLE;
    s_fault_reported[idx] = false;

    /* 先清驱动器故障（0xFB），再使能（0xFC） */
    (void)Motor_SendCmd(idx, MOTOR_CMD_CLEAR_FAULT);

    if (!Motor_Enable(idx, now_ms)) {
        return false;
    }

    return true;
}

/**
 * @brief 设定某台的 MIT 五元组。
 */

/**
 * @brief 把某台的当前位置设为 0 点（驱动器掉电保存）。
 */
bool Motor_SetZero(uint8_t idx)
{
    if (idx >= MOTOR_NUM) {
        return false;
    }

    if (!Motor_SendCmd(idx, MOTOR_CMD_SET_ZERO)) {
        return false;
    }

    /* 驱动器会把"当前位置"和"位置给定"同时置 0，本地状态跟着清 */
    s_motor[idx].pos = 0.0f;
    s_motor[idx].vel = 0.0f;
    s_motor[idx].cmd_pos = 0.0f;
    s_motor[idx].cmd_vel = 0.0f;

    return true;
}

/**
 * @brief 所有在线电机逐个置零。
 */
uint8_t Motor_SetZeroAll(void)
{
    uint8_t n = 0u;

    for (uint8_t i = 0u; i < MOTOR_NUM; i++) {
        if (Motor_SetZero(i)) {
            n++;
        }
    }

    return n;
}

/**
 * @brief 清除某台的驱动器故障。
 */
bool Motor_ClearFault(uint8_t idx)
{
    if (idx >= MOTOR_NUM) {
        return false;
    }

    if (!Motor_SendCmd(idx, MOTOR_CMD_CLEAR_FAULT)) {
        return false;
    }

    s_fault_reported[idx] = false;

    return true;
}

/**
 * @brief 清除所有电机的故障。
 */
uint8_t Motor_ClearFaultAll(void)
{
    uint8_t n = 0u;

    for (uint8_t i = 0u; i < MOTOR_NUM; i++) {
        if (Motor_ClearFault(i)) {
            n++;
        }
    }

    return n;
}

/**
 * @brief 设定某台的 MIT 五元组。
 */

void Motor_SetMit(uint8_t idx, float pos, float vel, float kp, float kd, float tor)
{
    if (idx >= MOTOR_NUM) {
        return;
    }

    s_motor[idx].cmd_pos = pos;
    s_motor[idx].cmd_vel = vel;
    s_motor[idx].cmd_kp = kp;
    s_motor[idx].cmd_kd = kd;
    s_motor[idx].cmd_tor = tor;
}

/**
 * @brief 逐台健康检查 + 按各自周期下发（1 kHz 调用）。
 * @param now_ms 当前时刻
 */
void Motor_Update(uint32_t now_ms)
{
    for (uint8_t i = 0u; i < MOTOR_NUM; i++) {
        motor_t *m = &s_motor[i];

        /* ---- 健康检查（可用 MOTOR_FAULT_DETECT_ENABLE 关闭） ---- */
#if (MOTOR_FAULT_DETECT_ENABLE != 0)
        if (m->state == MOTOR_STATE_RUN) {
            if ((now_ms - m->last_rx_ms) > MOTOR_RX_TIMEOUT_MS) {
                (void)Motor_SendCmd(i, MOTOR_CMD_DISABLE);
                m->state = MOTOR_STATE_FAULT;
            } else if ((m->fault != 1u) &&
                       ((now_ms - m->run_start_ms) > MOTOR_RUN_GRACE_MS)) {
                (void)Motor_SendCmd(i, MOTOR_CMD_DISABLE);
                m->state = MOTOR_STATE_FAULT;
            }
        } else if ((m->state == MOTOR_STATE_IDLE) && (m->rx_count > 0u)) {
            m->state = MOTOR_STATE_READY;
        }

#endif

        /* ---- 失能看门狗：驱动器报告 ERR=0（失能）就 1 秒后重新使能 ---- */
        if ((m->state == MOTOR_STATE_RUN) && (m->fault == 0u) && (m->rx_count > 0u)) {
            if (((now_ms - m->last_rx_ms) < 100u)) {         /* 反馈是新的才算 */
                if (s_disabled_since[i] == 0u) {
                    s_disabled_since[i] = now_ms;
                } else if ((now_ms - s_disabled_since[i]) > 1000u) {
                    (void)Motor_SendCmd(i, MOTOR_CMD_ENABLE); /* 重新使能 */
                    s_disabled_since[i] = 0u;
                }
            }
        } else {
            s_disabled_since[i] = 0u;
        }

        /* ---- 按周期下发 ---- */
        if ((now_ms - m->last_send_ms) < m->period_ms) {
            continue;
        }
        m->last_send_ms = now_ms;

        if (m->state == MOTOR_STATE_RUN) {
            if (!Motor_SendMitRaw(m, m->cmd_pos, m->cmd_vel, m->cmd_kp, m->cmd_kd, m->cmd_tor)) {
                g_motor_send_fail[i]++;
            }
        } else {
            /* 未使能：零刚度帧保通信，不发力 */
            if (!Motor_SendMitRaw(m, m->pos, 0.0f, 0.0f, 0.0f, 0.0f)) {
                g_motor_send_fail[i]++;
            }
        }

    }
}

/**
 * @brief 某台是否处于使能运行态。
 */
bool Motor_IsOnline(uint8_t idx)
{
    if (idx >= MOTOR_NUM) {
        return false;
    }

    /* 除了 RUN，还要求驱动器没报错（fault = 反馈帧 D0 高 4 位）
       ERR=0 失能 / ERR=1 已使能，都算正常；8~D 是过压/过流/过温/通讯丢失等故障 */
    const motor_t *m = &s_motor[idx];

    return (m->state == MOTOR_STATE_RUN) && ((m->fault == 0u) || (m->fault == 1u));
}

/**
 * @brief 读取某台电机的运行时对象。
 * @param idx 电机下标
 * @retval 对象指针；idx 越界返回 0
 */
const motor_t *Motor_Get(uint8_t idx)
{
    if (idx >= MOTOR_NUM) {
        return 0;
    }

    return &s_motor[idx];
}

/**
 * @brief 电机数量。
 */
uint8_t Motor_GetCount(void)
{
    return (uint8_t)MOTOR_NUM;
}
