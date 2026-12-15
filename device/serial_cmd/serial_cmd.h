#ifndef DM_SERIAL_CMD_H
#define DM_SERIAL_CMD_H
#include <stdint.h>
#define SERIAL_CMD_MAX_JOINTS 8u
#define SERIAL_CMD_STATUS_PERIOD_MS 40u
#define SERIAL_CMD_LINE_MAX 96u
void SerialCmd_Init(void);
void SerialCmd_Poll(uint32_t now_ms);
void SerialCmd_CalTick(uint32_t now_ms);
#endif
