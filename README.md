# robotic_arm —— 7 轴从臂（含末端执行器）

RoboMaster 从臂固件。基于 STM32H723VGT6，通过 **CAN1 + CAN2** 驱动 **7 个关节电机 + 1 个末端执行器**
（共 8 台达妙 DAMIAO 驱动器）。从串口接收主臂发来的位置帧，用 **MIT 位置模式**跟随主臂运动。

> 主臂工程：[sjjcpu/controller](https://github.com/sjjcpu/controller)

---

## 一、硬件平台

| 项 | 配置 |
|---|---|
| MCU | STM32H723VGT6（LQFP100） |
| 主频 | 275 MHz |
| RTOS | FreeRTOS（CMSIS-RTOS v2，tick = 1 kHz） |
| 电机驱动器 | 达妙 DM-MC-Board02 |
| 总线 | **CAN1 + CAN2**，均 1 Mbps |
| 调试/跟随口 | UART1（PA9 发 / PA10 收，115200） |

### 电机配置（`device/motor/motor.c` 的 `K_CFG[]`）

**7 个关节 + 1 个末端执行器，共 8 台驱动器**：

| 关节 | 总线 | CAN ID | 主 ID | PMAX | VMAX | TMAX | 周期 |
|---|---|---|---|---|---|---|---|
| J1 | CAN1 | 1 | 0x11 | 12.500 | 45 | 54 | 2 ms |
| J2 | CAN2 | 1 | 0x11 | 12.500 | 20 | 90 | 2 ms |
| J3 | CAN2 | 2 | 0x12 | 12.500 | 10 | 28 | 2 ms |
| J4 | CAN2 | 3 | 0x13 | 12.500 | 30 | 10 | 2 ms |
| J5 | CAN2 | 4 | 0x14 | 12.566 | 100 | 5 | 4 ms |
| J6 | CAN2 | 5 | 0x15 | 12.566 | 100 | 5 | 4 ms |
| J7 | CAN2 | 6 | 0x16 | 12.566 | 100 | 5 | 4 ms |
| **EE**（末端执行器，非关节） | CAN2 | 7 | 0x17 | 12.566 | 100 | 5 | 4 ms |

> ⚠️ `PMAX / VMAX / TMAX` **必须与驱动器里的实际设置一致**（达妙 MIT 协议是 12 bit 定定点编码，
> 量程不对会让位置/速度/力矩按比例缩放）。

---

## 二、目录结构与分层

```
robotic_arm/
├── application/          全局数据（关节枚举、系统状态）
├── bsp/                  板级支持：只管寄存器
│   ├── can/              FDCAN 收发（两条总线）
│   ├── uart/             UART1 发送（DMA）+ 接收（中断 + 环形缓冲）
│   └── LED/              WS2812 状态灯
├── device/               设备层
│   ├── motor/            达妙 MIT 协议、探测、使能、恢复
│   ├── joint/            关节抽象（目标/反馈/增益/零点）
│   ├── telemetry/        串口遥测格式化
│   └── slave_link/       主臂位置帧的接收与解析
├── task/                 任务层：**只调用，不实现**
│   ├── motor_task/       1 kHz 主任务（跟随 + 通信）
│   └── print_task/       100 ms 遥测上报
├── Core/                 CubeMX 生成的 HAL 初始化
├── Drivers/              ST HAL 库
├── Middlewares/          FreeRTOS
└── tools/                烧录脚本
```

**分层规则**：`task → device → bsp`，任务层只做调用。

---

## 三、上电流程

`task/motor_task/motor_task.c` 的 `Motor_Task()`：

```
① Motor_PowerOn()        打开两个电机口 + 5V
② LED_init()             状态灯
③ Motor_Init()           按 K_CFG 启动 CAN1 / CAN2
④ Motor_Probe()          逐台发零刚度帧，确认谁在线
⑤ Joint_Init()           关节表初始化
   Joint_EnableAll()     全部使能
   ✅ 绿 = 全部在线 / 黄 = 部分在线 / 红 = 一台都没有
⑥ 【置零】Disable → 等 300 ms → SetZeroAll → Enable
⑦ 设置跟随增益 kp/kd，目标对齐当前角度
⑧ SlaveLink_Init()       启动串口接收
⑨ 进入 1 kHz 主循环
```

**第 ⑥ 步是标定用的**：上电那一刻的姿态被记成零点。要关闭就把 `ZERO_ON_BOOT` 改成 0。

---

## 四、位置跟随

### 1. 数据来源

主臂每 **5 ms（200 Hz）** 发一帧 21 字节的二进制帧：

```
0xA5 0x5A | 版本 0x01 | 关节数 0x07 | 序号 | q0..q6 (int16 × 0.001 rad) | CRC16
```

`device/slave_link/slave_link.c` 用逐字节状态机解析（找帧头 → 收满 → 校验 CRC16），
不依赖 UART 空闲中断，误码帧直接丢弃。

### 2. 跟随逻辑（1 kHz 循环）

```c
SlaveLink_Poll(now);                    /* 解析串口收到的字节 */

if (SlaveLink_IsAlive(now)) {           /* 100 ms 内收到过有效帧 */
    n = SlaveLink_GetPositions(q, 7);
    for (j = 0; j < n; j++) {
        Joint_SetPos(j, K_FOLLOW_SIGN[j] * K_FOLLOW_SCALE[j] * q[j] + K_FOLLOW_OFFSET[j]);
    }
} else {
    /* 主臂掉线：保持当前位置，不松力、不跳变 */
    for (j = 0; j < Joint_GetCount(); j++) {
        Joint_SetPos(j, Joint_GetPos(j));
    }
}
```

### 3. 三个换算表

```
目标_j = K_FOLLOW_SIGN[j] × K_FOLLOW_SCALE[j] × q_主臂 + K_FOLLOW_OFFSET[j]
```

| 表 | 作用 | 什么时候改 |
|---|---|---|
| `K_FOLLOW_SIGN[8]` | 方向 | 从臂和主臂往相反方向转 |
| `K_FOLLOW_SCALE[8]` | 传动比 | 从臂转得比主臂多/少 |
| `K_FOLLOW_OFFSET[8]` | 零点偏置 | 两臂零位对不齐 |

**标定方法**（以 J5 为例）：

```
① 主臂 J5 摆到 A 位，读两边角度
② 主臂转到 B 位，再读两边角度
③ SCALE = Δq_主臂 / Δq_从臂
```

### 4. 跟随增益（`task/motor_task/motor_task.c`）

| 宏 | 默认 | 作用 |
|---|---|---|
| `FOLLOW_KP` | 30 | 位置刚度：越大跟得越紧，太大会抖 |
| `FOLLOW_KD` | 1.0 | 阻尼：抑制振荡 |
| `SLAVE_LINK_TIMEOUT_MS` | 100 | 多久没帧算掉线 |

---

## 五、安全策略

| 情况 | 行为 |
|---|---|
| 主臂正常发帧 | 跟随目标位置 |
| **主臂断线** | **保持当前位置**（不松力、不跳变） |
| CRC 校验失败 | 丢弃该帧，沿用上一帧 |
| 从臂电机掉线 | 每 500 ms 自动重连 |
| 上电时主臂没发帧 | 保持上电姿态 |

---

## 六、调参入口一览

### `task/motor_task/motor_task.c`

| 项 | 作用 |
|---|---|
| `FOLLOW_KP` / `FOLLOW_KD` | 跟随刚度 / 阻尼 |
| `ZERO_ON_BOOT` | 1 = 上电自动置零 |
| `MOTOR_RECOVER_PERIOD_MS` | 掉线重连周期 |
| `K_FOLLOW_SIGN[8]` | 关节方向 |
| `K_FOLLOW_SCALE[8]` | 传动比修正 |
| `K_FOLLOW_OFFSET[8]` | 零点偏置 |

### 其他

| 文件 | 内容 |
|---|---|
| `device/motor/motor.c` | `K_CFG[]`：总线 / CAN ID / PMAX / VMAX / TMAX / 周期 |
| `device/motor/motor.h` | `MOTOR_FAULT_DETECT_ENABLE`：掉线判定开关 |
| `device/joint/joint.h` | `JOINT_DEFAULT_KD`：默认阻尼 |
| `device/slave_link/slave_link.h` | `SLAVE_LINK_TIMEOUT_MS`：链路超时 |

---

## 七、串口

| 方向 | 用途 | 格式 |
|---|---|---|
| **RX（PA10）** | 收主臂位置帧 | 21 字节二进制，CRC16 |
| **TX（PA9）** | 调试遥测（可选） | 文本，7 关节 + 末端各一行，100 ms |

从臂的 TX 是**纯文本**，直接用串口助手就能看：

```
J1 pos=0.123 vel=-0.011 tor=0.066 trg=0.123 fault=1 on=1
...
EE pos=0.000 vel=0.000 tor=0.000 trg=0.000 fault=1 on=1   ← 末端执行器（非关节）
```

---

## 八、接线

```
主臂 PA9  (TX) →  从臂 PA10 (RX)     位置帧
主臂 GND       →  从臂 GND           必须共地
```

⚠️ **不要**把从臂 PA9 接回主臂 PA10——两边都在发，会互相干扰。

---

## 九、编译与烧录

### 编译

```powershell
cmake --build D:\STM32_Project\robotic_arm\cmake-build-debug
```

### 烧录

```bat
tools\flash_stlink.bat
```

脚本会先清理残留的 openocd 进程——**端口被占是最常见的烧录失败原因**。

手动命令：

```powershell
openocd -f daplink\dap-h7.cfg ^
        -c "adapter speed 250" ^
        -c "program cmake-build-debug/robotic_arm.elf verify reset exit"
```

> 无线 DAP 偶发 `CMSIS-DAP command CMD_INFO failed`，**拔插一次 USB** 即可恢复。

---

## 十、已知问题 / 待办

| 问题 | 状态 |
|---|---|
| J5 跟随比例偏大（转得比主臂多） | 标定 `K_FOLLOW_SCALE[4]` |
| 从臂电机参数表仍是占位值 | 需按驱动器实际 PMAX/VMAX/TMAX 核对 |
| 未做位置限幅保护 | 目标超出 ±3.14 时会被驱动器限住 |

---

## 十一、相关工程

| 仓库 | 说明 |
|---|---|
| [sjjcpu/controller](https://github.com/sjjcpu/controller) | 主臂（7 轴，发位置帧） |
| `robotic_arm`（本仓库） | 从臂（7 轴 + 末端执行器，跟随） |

协议两端必须一致：主臂 `device/master_link/master_link.h` ↔ 从臂 `device/slave_link/slave_link.h`。
