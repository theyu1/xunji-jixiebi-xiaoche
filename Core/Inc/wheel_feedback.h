#ifndef WHEEL_FEEDBACK_H
#define WHEEL_FEEDBACK_H
#include "yahboom_motor.h"
#define WHEEL_FEEDBACK_FRESH_MS 550U
#define WHEEL_FEEDBACK_QUIET_TICKS 2U
#define WHEEL_FEEDBACK_QUIET_NEED 2U
/* <=500ms native reporting plus bounded 50ms wire/poll margin. */
enum { WF_OK=0, WF_NO_FRAME=1, WF_STALE=2, WF_RX_ERROR=3, WF_JUMP=4, WF_MOVING=5, WF_QUALIFY=6 };
#define WHEEL_FEEDBACK_MIN_WINDOW_MS 40U
#define WHEEL_FEEDBACK_QUIET_CPS 35
#define WHEEL_FEEDBACK_STALL_MS 600U
#define WHEEL_FEEDBACK_ALIGN_STALL_MS 1200U
/* Feedback-only observer. Native V4 remains the sole motion controller. M1/M2/M3/M4. */
typedef struct {
 uint32_t started,valid,fault,fault_motor,seq,age_ms,dt_ms,quiet,moving,motion_mask,launch_count;
 int32_t cps[4],delta[4],total[4],out_pwm[4],last_cps[4],last_pwm[4];
 uint32_t bad_ms[4],stop_code,stop_ms,stop_mask,stop_phase;
 uint32_t reason,last_reason,last_seq,last_age_ms,last_quiet,rx_errors,rx_overflows,max_gap_ms,preflight_reconfigs;
 uint32_t postconfig_seq,postconfig_errors;
 uint32_t align_mode;
} WheelFeedback_Watch;
extern volatile WheelFeedback_Watch g_wheels;
void WheelFeedback_Update(const YahboomMotor_Stats_t *s,uint32_t stamp,uint32_t now);
void WheelFeedback_Trip(uint32_t code,uint32_t motor);
void WheelFeedback_Start(uint32_t now);
void WheelFeedback_NewLeg(void);
void WheelFeedback_PreflightReset(void);
void WheelFeedback_RequalifyAfterConfig(void);
void WheelFeedback_SetAlignMode(uint8_t enable);
void WheelFeedback_Command(const int32_t pwm[4],uint32_t now);
uint8_t WheelFeedback_Quiet(void);
uint8_t WheelFeedback_Stationary(void);
#endif
