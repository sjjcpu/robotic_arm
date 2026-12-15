#ifndef DM_MOTOR_TASK_H
#define DM_MOTOR_TASK_H

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 1 kHz 电机控制线程入口（在 Core/Src/freertos.c 里被 osThreadNew 创建）。
 *
 * 任务调度，运动保护和轨迹逻辑见 application/arm_control.c。
 * @param argument FreeRTOS 传入的线程参数，本任务不使用
 */
void Motor_Task(void *argument);

#ifdef __cplusplus
}
#endif

#endif /* DM_MOTOR_TASK_H */
