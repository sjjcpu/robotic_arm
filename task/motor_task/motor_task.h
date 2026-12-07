#ifndef DM_MOTOR_TASK_H
#define DM_MOTOR_TASK_H

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 1 kHz 电机控制线程入口（在 Core/Src/freertos.c 里被 osThreadNew 创建）。
 *
 * 本函数只做调度与 API 调用，控制逻辑全在 device/motor。
 * @param argument FreeRTOS 传入的线程参数，本任务不使用
 */
void Motor_Task(void *argument);

#ifdef __cplusplus
}
#endif

#endif /* DM_MOTOR_TASK_H */
