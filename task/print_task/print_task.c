/**
 * @file  print_task.c
 * @brief 100 Hz 遥测任务（从臂）：把 7 个关节 + 末端执行器的信息以文本形式从串口1（DMA）发出去
 *
 * 输出（每 100 ms 一组，每个关节一行）：
 *     J1 pos=0.123 vel=-0.011 tor=0.066 trg=0.123 fault=1 on=1
 *     ...
 *     EE pos=0.000 vel=0.000 tor=0.000 trg=0.000 fault=1 on=1
 *
 * 字段顺序固定：pos → vel → tor → target → fault → online
 *
 * @note 用网页界面（tools/ui）控电机时把 PRINT_TASK_ENABLE 置 0，
 *       否则文本遥测会和界面的状态行抢串口 DMA。
 */
#include "print_task.h"

#include "cmsis_os2.h"
#include "global_data.h"
#include "joint.h"
#include "main.h"
#include "telemetry.h"

/** 上报周期（毫秒） */
#define PRINT_TASK_PERIOD_MS 100u

/** 1 = 发文本遥测；0 = 关闭（用网页界面时关掉） */
#define PRINT_TASK_ENABLE 0

/** 上报哪些字段（可按位或） */
#define PRINT_FIELDS                                                                   \
    ((uint32_t)(JOINT_INFO_POS | JOINT_INFO_VEL | JOINT_INFO_TOR | JOINT_INFO_TARGET | \
                JOINT_INFO_FAULT | JOINT_INFO_ONLINE))

/**
 * @brief 遥测任务入口。
 * @param argument FreeRTOS 线程参数，本任务不使用
 */
void Print_Task(void *argument)
{
    (void)argument;

#if (PRINT_TASK_ENABLE != 0)
    for (;;) {
        /* 7 个关节 + 末端执行器，每个一行，带字段名 */
        (void)Telemetry_SendJoint(8u, PRINT_FIELDS,
                                  JOINT_J1, JOINT_J2, JOINT_J3, JOINT_J4,
                                  JOINT_J5, JOINT_J6, JOINT_J7, JOINT_EE);

        osDelay(PRINT_TASK_PERIOD_MS);
    }
#else
    /* 不使用时直接退出任务，把串口让给上位机界面 */
    osThreadExit();
#endif
}
