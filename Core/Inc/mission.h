#ifndef MISSION_H
#define MISSION_H
#include <stdint.h>
/* One immutable record of the first mission fault, prior to shutdown. */
typedef struct {
 uint32_t valid,reason,state,station,arm_state,ready,wheel_valid,quiet,moving,camera_mode,turn_index,motion_mask;
 uint32_t last,error; int32_t yaw; uint32_t camera_frames,age_ms,camera_stable,arm_wait,arm_command,home;
 int32_t cps[4]; uint32_t elapsed_ms,wheel_seq;
} MissionFaultSnapshot;
extern volatile MissionFaultSnapshot g_mission_diag;
void Mission_Init(void);
void Mission_Service(void);
void Mission_Rx(void);
void Mission_RxError(void);
uint8_t Mission_OwnsArm(void);
uint32_t Mission_TakeArmCommand(void);
#endif
