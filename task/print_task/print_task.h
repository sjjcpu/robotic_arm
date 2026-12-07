#ifndef DM_PRINT_TASK_H
#define DM_PRINT_TASK_H

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 100 Hz 遥测线程入口（在 Core/Src/freertos.c 里被 osThreadNew 创建）。
 *
 * 只读电机反馈并发送，不参与控制。
 * @param argument FreeRTOS 传入的线程参数，本任务不使用
 */
void Print_Task(void *argument);

#ifdef __cplusplus
}
#endif

#endif /* DM_PRINT_TASK_H */
