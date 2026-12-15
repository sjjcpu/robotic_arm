#ifndef ARM_CONTROL_H
#define ARM_CONTROL_H
#include "joint.h"

/* Units: rad, rad/s, rad/s^2, ms. Validate on the actual mechanism. */
#define ARM_VMAX          0.45f
#define ARM_AMAX          1.00f
#define ARM_MAX_REQUEST   0.20f
#define ARM_MAX_LEAD      0.12f
#define ARM_MAX_SPEED_FB  1.20f
#define ARM_MAX_FB_STEP   0.08f
#define ARM_FEEDBACK_MARGIN 0.01f
#define ARM_MANUAL_MS     300u
#define ARM_MAX_GAP_MS    10u
#define ARM_KP_MAX        100.0f
#define ARM_KD_MAX        3.0f
#define ARM_KP_RATE       200.0f
#define ARM_KD_RATE       6.0f
#define ARM_TOR_RATE      8.0f

typedef enum { ARM_OFF, ARM_STARTING, ARM_ACTIVE, ARM_HOLD, ARM_FAULT } arm_state_t;
typedef struct {
    arm_state_t state;
    char mode; /* M, F, O */
    const char *reason;
    float kp, kd, scale;
    bool ff, play_ff;
} arm_status_t;
const arm_status_t *Arm_Status(void);
uint8_t Arm_BadMask(void);
void Arm_Init(uint32_t now);
void Arm_Tick(uint32_t now);
void Arm_Stop(const char *reason);
void Arm_Disable(void);
void Arm_Enable(uint32_t now);
void Arm_Zero(uint32_t now);
void Arm_ZeroSelected(uint8_t mask, uint32_t now);
void Arm_Mode(char mode, uint32_t now);
void Arm_Heartbeat(uint32_t now);
void Arm_Manual(const float *ui, int axis, uint32_t now);
void Arm_Gains(float kp, float kd);
void Arm_Scale(float scale);
void Arm_Feedforward(bool enabled, bool playback);
void Arm_Learn(bool enable, uint32_t now);
#endif
