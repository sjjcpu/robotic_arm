#include "motor_task.h"
#include "LED.h"
#include "cmsis_os2.h"
#include "global_data.h"
#include "main.h"
#include "serial_cmd.h"
#include "slave_link.h"
#include "arm_control.h"
#include "uart.h"

void Motor_Task(void *argument)
{
    (void)argument;
    Motor_PowerOn();
    osDelay(200u);
    LED_init();
    Motor_Init();
    Motor_Probe(HAL_GetTick());
    Joint_Init();
    Joint_DisableAll();
    SlaveLink_Init();
    SerialCmd_Init();
    Arm_Init(HAL_GetTick());
    g_global.system_running = 1u;

    int last = -1;
    for (;;) {
        Joint_Poll();
        const uint32_t now = HAL_GetTick();
        SerialCmd_Poll(now);
        Arm_Tick(now);
        Joint_Send(now);
        SerialCmd_CalTick(now);
        int state = Arm_Status()->state;
        if (last != state) {
            LED_set_color(state==ARM_ACTIVE ? 0 : 32, state==ARM_FAULT ? 0 : 16,
                          state==ARM_OFF ? 32 : 0);
            last = state;
        }
        g_global.online_count = Joint_OnlineCount();
        g_global.loop_tick++;
        osDelay(1u);
    }
}
