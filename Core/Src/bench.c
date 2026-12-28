/* AutoHome field build. PB10 is TX only. g_home is a sequence mask.
 * Drive feedback is unavailable. Start empty at the verified near-home pose. */
#include "bench.h"
#include "mission.h"
#include "offline.h"
#include "arm_stepper.h"
#include "arm_gripper.h"
#include "usart.h"
#include "tim.h"
#include <math.h>

volatile uint32_t g_cmd, g_state, g_error, g_last;
volatile uint32_t g_pairs, g_home, g_axis, g_saved, g_ready, g_angle;
volatile int32_t g_yaw;
volatile uint32_t g_combo_stage;
/* Preview only: values in degrees and mm, never sent to the motor bus. */
volatile uint32_t g_ik_valid, g_ik_slot;
volatile float g_ik_x, g_ik_y, g_ik_z;
volatile float g_ik_rot, g_ik_low, g_ik_high;
volatile float g_ik_fk_x, g_ik_fk_y, g_ik_fk_z;
/* These are commanded waypoints, not measured actual position. */
volatile uint32_t g_cp2_active, g_cp2_stage;
volatile uint32_t g_return_active;
volatile uint32_t g_rec_active, g_rec_stage;
volatile int32_t g_rec_yaw;
/* Six-slot project pickup: commanded state, not measured feedback. */
volatile uint32_t g_pick_slot, g_pick_phase, g_pick_stage, g_pick_last;
volatile float g_pick_r, g_pick_z, g_pick_yaw;
static uint8_t pick_action, pick_hover, pick_loaded;
static float pick_radius, pick_target_yaw;
static ArmJointsDeg_t pick_points[16];
static float pick_radii[16], pick_heights[16];
static uint32_t pick_step(void);
static uint32_t pick_run(uint32_t c);
volatile float g_cp2_r, g_cp2_z, g_cp2_rot, g_cp2_low, g_cp2_high;

/* 0=精简现场固件(满足 Keil 32 KB 限制，保留全部自动回零/转角/取料命令)；1=开启历史手工台架调试命令 */
#define BENCH_ENABLE_LEGACY_CMDS 0U

static uint8_t home_step, zero_axis;
static uint32_t boot, started, delay_ms;
static int path, level;
static uint8_t servo, servo_sweep, servo_target, quick_home_axis;
static const int angle[]={0,10,30,60,90};
#if BENCH_ENABLE_LEGACY_CMDS
static uint8_t rec_used;
static uint32_t save_time, pending_save;
static int32_t combo_yaw;
static uint8_t combo_auto_next, combo_auto_end;
static const float target_yz[][2]={{194,120},{204,120},{204,110},{220,125},{220,90}};
#endif
/* Fast responsive field build:
 * - Simultaneous 3-axis near-homing at 45 rpm (~750 ms total instead of ~7.8 s)
 * - Direct smooth base yaw rotation at 60 rpm (~1.4 s for 90 deg instead of ~7 s)
 * - Clean 3-waypoint CP2 center pickup at 35 rpm (car aligns target to y=0 first)
 * Still PB10 transmit-only; start empty at the verified near-home pose. */
#define FAST_HOME_VEL_RPM         45U
#define FAST_HOME_SYNC_WAIT_MS    700U
#define FAST_YAW_VEL_RPM          60U
#define FAST_YAW_ACC              35U
#define FAST_PICK_VEL_RPM         35U
#define FAST_PICK_ACC             30U
#define FAST_MOTION_SETTLE_MS     250U
#define FAST_GRIP_OPEN_WAIT_MS    250U
#define FAST_GRIP_SETTLE_MS       200U
#define FAST_GRIP_STEP_MS         12U
static uint32_t motion_wait_ms(ArmJointsDeg_t from,ArmJointsDeg_t to,uint16_t rpm)
{
    float motor_deg=fmaxf(fabsf(to.rot_deg-from.rot_deg)*ARM_GEAR_RATIO_ROT,
                         fmaxf(fabsf(to.low_deg-from.low_deg)*ARM_GEAR_RATIO_LOW,
                               fabsf(to.high_deg-from.high_deg)*ARM_GEAR_RATIO_HIGH));
    if(!rpm) return 2000U;
    return FAST_MOTION_SETTLE_MS+(uint32_t)ceilf(motor_deg*1000.0f/(6.0f*(float)rpm));
}
static uint32_t yaw_wait_ms(float from,float to,uint16_t rpm)
{
    ArmJointsDeg_t a={0,0,90}, b={0,0,90};
    a.rot_deg=from; b.rot_deg=to;
    return motion_wait_ms(a,b,rpm);
}

static void stop(uint32_t e)
{
    if (quick_home_axis) {
        Emm_V5_Origin_Interrupt(ARM_ID_ROT);
        Emm_V5_Origin_Interrupt(ARM_ID_LOW);
        Emm_V5_Origin_Interrupt(ARM_ID_HIGH);
    } else if (g_last>=41 && g_last<=43 && g_state==2)
        Emm_V5_Origin_Interrupt((uint8_t)(g_last-40));
    Arm_Stepper_StopAll();
    g_error=e;
    g_state=3;
    g_ready=0;
    servo_sweep=0;
    quick_home_axis=0;
    zero_axis=0;
    home_step=0;
#if BENCH_ENABLE_LEGACY_CMDS
    combo_auto_next=0;
    combo_auto_end=0;
    pending_save=0;
#endif
    g_combo_stage=0;
    g_cp2_active=0;
    g_return_active=0;
    g_rec_active=0;
    pick_action=0;
    if(g_pick_phase) g_pick_phase=9; /* fault: physical pose uncertain */
}

void Bench_Init(void)
{
    Arm_Stepper_Init(&huart3);
    boot=HAL_GetTick();
}

#if BENCH_ENABLE_LEGACY_CMDS
/* Separate assisted pickup sequence. Stages only advance after explicit commands;
 * no automatic start, no chassis, no unloaded/loaded arrival feedback. */
static uint32_t combo_move(int next, uint32_t stage)
{
    if(next<0 || next>4 || next==path || next>path+1 || next<path-1) return 2;
    ArmJointsDeg_t pose;
    /* Solve verified radial-height pose, then retain the selected 0 or +/-90 yaw. */
    if(!Arm_IK_Solve(0,target_yz[next][0],target_yz[next][1],&pose)) return 6;
    pose.rot_deg=(float)combo_yaw;
    if(!Arm_Stepper_MoveJointsSync(pose,10,ARM_DEFAULT_ACC)) return 6;
    path=next;
    g_combo_stage=stage;
    delay_ms=4000;
    return 0;
}

static uint32_t combo_run(uint32_t c)
{
    const uint32_t open=(uint32_t)GRIPPER_OPEN_DEG;
    const uint32_t closed=(uint32_t)GRIPPER_CLOSE_DEG;
    if(!g_ready || g_axis || (g_yaw!=0 && g_yaw!=90 && g_yaw!=-90)) return 4;
    if(c==100 && !g_combo_stage && !path && !servo) {
        combo_yaw=g_yaw;
        Arm_Gripper_Init(&htim3,TIM_CHANNEL_1);
        g_angle=open;
        Arm_Gripper_SetAngle((float)open);
        servo=1;
        g_combo_stage=1;
        delay_ms=1000;
        return 0;
    }
    if(!servo || !g_combo_stage || g_yaw!=combo_yaw) return 2;
    if(c>=101 && c<=104 && g_angle==open && g_combo_stage==c-100U && path==(int)c-101)
        return combo_move((int)c-100,c-99U);
    if(c==105 && g_combo_stage==5 && path==4 && g_angle==open) {
        servo_target=(uint8_t)closed;
        servo_sweep=1;
        g_combo_stage=6;
        return 0;
    }
    if(c==106 && g_combo_stage==6 && path==4 && g_angle==closed)
        return combo_move(3,7);
    if(c==107 && g_combo_stage==7 && path==3 && g_angle==closed)
        return combo_move(4,8);
    if(c==108 && g_combo_stage==8 && path==4 && g_angle==closed) {
        servo_target=(uint8_t)open;
        servo_sweep=1;
        g_combo_stage=9;
        return 0;
    }
    if(c>=109 && c<=112 && g_angle==open && g_combo_stage==c-100U && path==113-(int)c)
        return combo_move(112-(int)c,c-99U);
    if(c==113 && g_combo_stage==13 && !path && g_angle==open) {
        Arm_Gripper_Relax();
        servo=0;
        g_angle=0;
        g_combo_stage=0;
        delay_ms=400;
        return 0;
    }
    return 2;
}
#endif /* BENCH_ENABLE_LEGACY_CMDS */
/* Simultaneous 3-axis single-turn near-homing keeps the 10 ms chassis loop alive
 * and finishes in ~750 ms instead of 7.8 s. Never persists zero to flash. */
enum { POWER_WAIT=1, PARAM_WAIT, SEEK_WAIT };


static void quick_home_start(uint8_t id)
{
    uint8_t a;
    quick_home_axis=id;
    g_axis=id;
    home_step=POWER_WAIT;
    for(a=1U;a<=3U;a++) {
        Emm_V5_En_Control(a,true,false);
        HAL_Delay(2);
    }
    delay_ms=30U;
}

static void service_home(void)
{
    static const uint16_t sl_ma[3]={ARM_HOME_SL_MA_ROT,ARM_HOME_SL_MA_LOW,ARM_HOME_SL_MA_HIGH};
    uint8_t a;
    switch(home_step) {
    case POWER_WAIT:
        for(a=1U;a<=3U;a++) {
            Emm_V5_Origin_Modify_Params(a,false,EMM_ORIGIN_NEAR,EMM_DIR_CW,FAST_HOME_VEL_RPM,
                FAST_HOME_SYNC_WAIT_MS,ARM_HOME_SL_VEL_RPM,sl_ma[a-1U],ARM_HOME_SL_MS,false);
            HAL_Delay(2);
        }
        delay_ms=20U;
        home_step=PARAM_WAIT;
        break;
    case PARAM_WAIT:
        for(a=1U;a<=3U;a++) {
            Emm_V5_Origin_Trigger_Return(a,EMM_ORIGIN_NEAR,true);
            HAL_Delay(2);
        }
        Emm_V5_Synchronous_motion(EMM_V5_BROADCAST_ADDR);
        delay_ms=FAST_HOME_SYNC_WAIT_MS;
        home_step=SEEK_WAIT;
        break;
    case SEEK_WAIT:
        g_home=7U;
        quick_home_axis=0U;
        home_step=0U;
        g_axis=0U;
        g_state=1U;
        break;
    default: stop(6U); return;
    }
    started=HAL_GetTick();
    if(Emm_TxFailed()) stop(7U);
}
static void service_zero(void)
{
    if(zero_axis==3U) {
        zero_axis=0U;
        g_ready=1U;
        g_state=1U;
        return;
    }
    ++zero_axis;
    Emm_V5_Reset_CurPos_To_Zero(zero_axis);
    started=HAL_GetTick();
    delay_ms=10U;
    if(Emm_TxFailed()) stop(7U);
}
#if BENCH_ENABLE_LEGACY_CMDS
/* Batch only previously validated empty-gripper approach / released return.
 * Grasp, lift, lower and release stay explicit operator checkpoints. */
static uint32_t combo_group_start(uint32_t c)
{
    uint32_t result;
    if(combo_auto_next) return 2;
    if(c==114) {
        result=combo_run(100);
        if(!result) { combo_auto_next=101; combo_auto_end=104; }
        return result;
    }
    if(c==115) {
        result=combo_run(109);
        if(!result) { combo_auto_next=110; combo_auto_end=113; }
        return result;
    }
    return 1;
}
#endif

static uint32_t auto_return_step(void);

static void finish_timed_command(void)
{
    if(pick_action) {
        g_error=pick_step();
        started=HAL_GetTick();
        if(Emm_TxFailed()) { stop(7); return; }
        if(g_error) { stop(g_error); return; }
        if(!pick_action) g_state=1;
        return;
    }
    if(g_return_active) {
        g_error=auto_return_step();
        started=HAL_GetTick();
        if(Emm_TxFailed()) { stop(7); return; }
        if(g_error) { stop(g_error); return; }
        if(!g_return_active) g_state=1;
        return;
    }
#if BENCH_ENABLE_LEGACY_CMDS
    {
        uint8_t next=combo_auto_next;
        if(!next) { g_state=1; return; }
        g_error=combo_run(next);
        started=HAL_GetTick();
        if(Emm_TxFailed()) { stop(7); return; }
        if(g_error) {
            combo_auto_next=0;
            combo_auto_end=0;
            g_state=1;
            return;
        }
        if(next==combo_auto_end) {
            combo_auto_next=0;
            combo_auto_end=0;
        } else {
            combo_auto_next=(uint8_t)(next+1U);
        }
        return;
    }
#else
    g_state=1;
#endif
}
#if BENCH_ENABLE_LEGACY_CMDS
/* 120..125 = L1,L2,L3,R1,R2,R3; pure IK/FK dry run. */
static uint32_t preview_cp2(uint32_t c)
{
    static const float xyz[6][3]={
        {-330,-110,10},{-330,0,10},{-330,110,10},
        {330,110,10},{330,0,10},{330,-110,10}
    };
    uint32_t i=c-120U;
    ArmJointsDeg_t j={0,0,0};
    float x=0,y=0,z=0;
    g_ik_valid=0;
    g_ik_slot=i+1U;
    g_ik_x=xyz[i][0]; g_ik_y=xyz[i][1]; g_ik_z=xyz[i][2];
    g_ik_rot=0; g_ik_low=0; g_ik_high=0;
    g_ik_fk_x=0; g_ik_fk_y=0; g_ik_fk_z=0;
    if(!Arm_IK_Solve(xyz[i][0],xyz[i][1],xyz[i][2],&j)) return 6;
    if(!Arm_FK_Solve(j,&x,&y,&z)) return 6;
    g_ik_rot=j.rot_deg; g_ik_low=j.low_deg; g_ik_high=j.high_deg;
    g_ik_fk_x=x; g_ik_fk_y=y; g_ik_fk_z=z;
    g_ik_valid=1;
    delay_ms=0;
    return 0;
}

/* R2 empty-arm test: fixed yaw +90, each command sends one waypoint.
   130 enters from verified home arm pose, 131 advances, 132 retreats,
   133 releases the session only after returning. No auto stepping. */
static const float cp2_r2_path[][2]={
    {266,140},{280,140},{295,140},{310,140},{325,140},{330,140},
    {330,120},{330,100},{330,80},{330,60},{330,45},{330,30},{330,20},{330,10}
};
#define CP2_R2_LAST ((uint32_t)(sizeof(cp2_r2_path)/sizeof(cp2_r2_path[0])-1U))

static void cp2_preview_pose(uint32_t stage, ArmJointsDeg_t j)
{
    g_cp2_r=cp2_r2_path[stage][0];
    g_cp2_z=cp2_r2_path[stage][1];
    g_cp2_rot=j.rot_deg; g_cp2_low=j.low_deg; g_cp2_high=j.high_deg;
}

static uint32_t cp2_motion(uint32_t c)
{
    ArmJointsDeg_t j={90,0,90};
    uint32_t next;
    if(!g_ready || g_axis || path || servo || g_combo_stage ||
       g_yaw!=90 || level!=4) return 4;
    if(c==130) {
        if(g_cp2_active) return 2;
        g_cp2_stage=0;
        cp2_preview_pose(0,j);
        g_cp2_active=1;
        delay_ms=0;
        return 0;
    }
    if(!g_cp2_active) return 2;
    if(c==133) {
        if(g_cp2_stage!=0) return 2;
        g_cp2_active=0;
        delay_ms=0;
        return 0;
    }
    if(c==131 && g_cp2_stage<CP2_R2_LAST) next=g_cp2_stage+1U;
    else if(c==132 && g_cp2_stage>0) next=g_cp2_stage-1U;
    else return 2;
    if(next!=0 && !Arm_IK_Solve(cp2_r2_path[next][0],0,cp2_r2_path[next][1],&j)) return 6;
    if(fabsf(j.rot_deg-g_cp2_rot)>0.2f || fabsf(j.low_deg-g_cp2_low)>10.0f ||
       fabsf(j.high_deg-g_cp2_high)>10.0f) return 6;
    if(!Arm_Stepper_MoveJointsSync(j,10,ARM_DEFAULT_ACC)) return 6;
    g_cp2_stage=next;
    cp2_preview_pose(next,j);
    delay_ms=4000;
    return 0;
}
#endif /* BENCH_ENABLE_LEGACY_CMDS */

/* 134: return along the already verified empty-arm path.
   This is not power-up homing: no zero is written, and no unknown pose is accepted.
   UART has no arrival feedback; operator must supervise and be able to cut power.
   Gripper must be inactive; do not run with a carried object. */
static uint32_t auto_return_step(void)
{
    ArmJointsDeg_t j={0,0,90};
    if(!g_ready || g_axis || path || servo || g_combo_stage) return 4;
#if BENCH_ENABLE_LEGACY_CMDS
    if(combo_auto_next) return 4;
    if(g_cp2_active) {
        if(g_cp2_stage>CP2_R2_LAST || g_yaw!=90 || level!=4) return 2;
        if(g_cp2_stage>0) return cp2_motion(132);
        return cp2_motion(133);
    }
#endif
    if(g_yaw==0) {
        if(level!=0) return 2;
        g_return_active=0;
        delay_ms=0;
        return 0;
    }
    if(level<1 || level>4 || (g_yaw!=angle[level] && g_yaw!=-angle[level])) return 2;
    /* Direct smooth return to 0 deg in a single move instead of 4 stops. */
    j.rot_deg=0.0f;
    if(!Arm_Stepper_MoveJointsSync(j,FAST_YAW_VEL_RPM,FAST_YAW_ACC)) return 6;
    delay_ms=yaw_wait_ms((float)g_yaw,0.0f,FAST_YAW_VEL_RPM);
    level=0;
    g_yaw=0;
    return 0;
}

#if BENCH_ENABLE_LEGACY_CMDS
/* One-time supervised recovery from the known R2 stage 13 ONLY, after MCU
   state loss with all drivers continuously powered and their original
   absolute position counters confirmed by the operator. No homing, enable
   commands, zero writes, or readiness override. 135 arms without motion,
   136 moves exactly one previously verified reverse waypoint, 137 exits
   only at commanded home. A fresh normal homing check is still required. */
static uint32_t recovery_run(uint32_t c)
{
    ArmJointsDeg_t j={90,0,90};
    uint32_t next;
    int next_yaw;
    if(g_ready || g_home || g_axis || path || level || g_yaw ||
       servo || g_cp2_active || g_combo_stage || g_return_active || g_pick_phase) return 4;
    if(c==135) {
        if(rec_used || g_rec_active || CP2_R2_LAST!=13U) return 2;
        rec_used=1;
        g_rec_active=1;
        g_rec_stage=13;
        g_rec_yaw=90;
        delay_ms=0;
        return 0;
    }
    if(!g_rec_active) return 2;
    if(c==137) {
        if(g_rec_stage || g_rec_yaw) return 2;
        g_rec_active=0;
        delay_ms=0;
        return 0;
    }
    if(c!=136) return 1;
    if(g_rec_stage) {
        if(g_rec_stage>13 || g_rec_yaw!=90) return 2;
        next=g_rec_stage-1U;
        if(next && !Arm_IK_Solve(cp2_r2_path[next][0],0,cp2_r2_path[next][1],&j)) return 6;
        if(!Arm_Stepper_MoveJointsSync(j,10,ARM_DEFAULT_ACC)) return 6;
        g_rec_stage=next;
        delay_ms=4000;
        return 0;
    }
    switch(g_rec_yaw) {
        case 90: next_yaw=60; break;
        case 60: next_yaw=30; break;
        case 30: next_yaw=10; break;
        case 10: next_yaw=0; break;
        default: return 2;
    }
    j.rot_deg=(float)next_yaw;
    if(!Arm_Stepper_MoveJointsSync(j,10,ARM_DEFAULT_ACC)) return 6;
    g_rec_yaw=next_yaw;
    delay_ms=4000;
    return 0;
}
#endif /* BENCH_ENABLE_LEGACY_CMDS */

/* Six calibrated slots; no chassis movement and no automatic start on boot.
 * SELECT 140..145 starts open-gripper approach; 146 descends after hover
 * inspection; 147 grips then returns holding the block; 148 returns empty
 * only; 149 opens at home when the operator has supported/removed the block.
 * Stops latch a fault; never infer arrival or recovered pose from UART TX. */
enum { PICK_TURN=1, PICK_EXTEND, PICK_LOWER, PICK_CLOSE, PICK_RETRACT,
       PICK_TURN_HOME, PICK_OPEN_HOME };
static uint32_t pick_add(float r, float z)
{
    uint32_t i=g_pick_last+1U;
    ArmJointsDeg_t j;
    float x,y,fx,fy,fz;
    float a=pick_target_yaw*0.017453292519943295f;
    if(i>=16U) return 6;
    x=r*sinf(a); y=r*cosf(a);
    if(!Arm_IK_Solve(x,y,z,&j) || !Arm_FK_Solve(j,&fx,&fy,&fz) ||
       fabsf(fx-x)>0.25f || fabsf(fy-y)>0.25f || fabsf(fz-z)>0.25f ||
       fabsf(j.low_deg-pick_points[i-1U].low_deg)>35.0f ||
       fabsf(j.high_deg-pick_points[i-1U].high_deg)>35.0f) return 6;
    pick_points[i]=j; pick_radii[i]=r; pick_heights[i]=z;
    g_pick_last=i;
    return 0;
}

static uint32_t pick_plan(uint32_t slot)
{
    static const float xyz[6][2]={{-330,-110},{-330,0},{-330,110},
                                  {330,110},{330,0},{330,-110}};
    static const float height[]={75,10};
    ArmJointsDeg_t j;
    uint32_t i,e;
    if(slot<1U || slot>6U) return 2;
    if(!Arm_IK_Solve(xyz[slot-1U][0],xyz[slot-1U][1],10,&j)) return 6;
    pick_radius=sqrtf(xyz[slot-1U][0]*xyz[slot-1U][0]+
                      xyz[slot-1U][1]*xyz[slot-1U][1]);
    pick_target_yaw=j.rot_deg;
    g_pick_last=0;
    pick_points[0].rot_deg=pick_target_yaw;
    pick_points[0].low_deg=0; pick_points[0].high_deg=90;
    pick_radii[0]=266; pick_heights[0]=140;
    /* Smooth 3-step trajectory: extend to hover (r,140), mid-drop (r,75), grasp (r,10). */
    e=pick_add(pick_radius,140); if(e) return e;
    pick_hover=(uint8_t)g_pick_last;
    for(i=0;i<sizeof(height)/sizeof(height[0]);i++) {
        e=pick_add(pick_radius,height[i]); if(e) return e;
    }
    return 0;
}

static uint32_t pick_waypoint(uint32_t stage)
{
    if(stage>g_pick_last || fabsf(g_pick_yaw-pick_target_yaw)>0.15f) return 2;
    if(!Arm_Stepper_MoveJointsSync(pick_points[stage],FAST_PICK_VEL_RPM,FAST_PICK_ACC)) return 7;
    delay_ms=motion_wait_ms(pick_points[g_pick_stage],pick_points[stage],FAST_PICK_VEL_RPM);
    g_pick_stage=stage;
    g_pick_r=pick_radii[stage]; g_pick_z=pick_heights[stage];
    return 0;
}

static uint32_t pick_turn(float target)
{
    ArmJointsDeg_t j={0,0,90};
    float d=target-g_pick_yaw;
    float step=90.0f;
    uint16_t rpm=FAST_YAW_VEL_RPM;
    if(g_pick_stage!=0) return 2;
    /* Keep smaller increments only if yaw exceeds +/-90 deg. */
    if(fabsf(target)>90.01f || fabsf(g_pick_yaw)>90.01f) {
        step=20.0f; rpm=35U;
    }
    if(d>step) d=step;
    if(d<-step) d=-step;
    j.rot_deg=g_pick_yaw+d;
    if(fabsf(j.rot_deg-target)<0.01f) j.rot_deg=target;
    if(!Arm_Stepper_MoveJointsSync(j,rpm,FAST_YAW_ACC)) return 7;
    delay_ms=yaw_wait_ms(g_pick_yaw,j.rot_deg,rpm);
    g_pick_yaw=j.rot_deg;
    g_yaw=(int32_t)(j.rot_deg+(j.rot_deg>=0?0.5f:-0.5f));
    return 0;
}

static uint32_t pick_step(void)
{
    switch(pick_action) {
        case PICK_TURN:
            if(fabsf(pick_target_yaw-g_pick_yaw)>0.01f)
                return pick_turn(pick_target_yaw);
            pick_action=PICK_EXTEND;
            /* fall through */
        case PICK_EXTEND:
            if(g_pick_stage<pick_hover) return pick_waypoint(g_pick_stage+1U);
            g_pick_phase=2; pick_action=0; return 0; /* hover checkpoint */
        case PICK_LOWER:
            if(g_pick_stage<g_pick_last) return pick_waypoint(g_pick_stage+1U);
            g_pick_phase=3; pick_action=0; return 0; /* grasp checkpoint */
        case PICK_CLOSE:
            if(g_angle!=(uint32_t)GRIPPER_CLOSE_DEG) return 5;
            pick_loaded=1; pick_action=PICK_RETRACT;
            /* fall through */
        case PICK_RETRACT:
            if(g_pick_stage>0) return pick_waypoint(g_pick_stage-1U);
            pick_action=PICK_TURN_HOME;
            /* fall through */
        case PICK_TURN_HOME:
            if(fabsf(g_pick_yaw)>0.01f) return pick_turn(0);
            if(pick_loaded) {
                g_pick_phase=5; pick_action=0; /* hold; never auto-release */
            } else {
                Arm_Gripper_Relax(); servo=0; g_angle=0;
                g_pick_phase=0; pick_action=0; g_pick_slot=0;
            }
            return 0;
        case PICK_OPEN_HOME:
            if(g_angle!=(uint32_t)GRIPPER_OPEN_DEG) return 5;
            Arm_Gripper_Relax(); servo=0; g_angle=0;
            pick_loaded=0; g_pick_phase=0; pick_action=0; g_pick_slot=0;
            return 0;
        default: return 2;
    }
}

static uint32_t pick_run(uint32_t c)
{
    uint32_t e;
    if(!g_ready || g_axis || path || g_cp2_active ||
       g_combo_stage || g_rec_active || g_return_active || pick_action) return 4;
    if(c>=140 && c<=145) {
        if(g_pick_phase || servo) return 2;
        if(!((!g_yaw && !level) || (level==4 &&
             ((c<=142 && g_yaw==-90) || (c>=143 && g_yaw==90))))) return 2;
        e=pick_plan(c-139U); if(e) return e;
        g_pick_slot=c-139U; g_pick_stage=0; g_pick_yaw=(float)g_yaw;
        level=0;
        g_pick_r=266; g_pick_z=140; pick_loaded=0;
        Arm_Gripper_Init(&htim3,TIM_CHANNEL_1);
        g_angle=(uint32_t)GRIPPER_OPEN_DEG;
        Arm_Gripper_SetAngle((float)g_angle);
        servo=1; g_pick_phase=1; pick_action=PICK_TURN;
        delay_ms=FAST_GRIP_OPEN_WAIT_MS; return 0;
    }
    if(!g_pick_phase || !servo) return 2;
    if(c==146 && g_pick_phase==2 && g_angle==(uint32_t)GRIPPER_OPEN_DEG) {
        g_pick_phase=1; pick_action=PICK_LOWER;
        return pick_step();
    }
    if(c==147 && g_pick_phase==3 && g_angle==(uint32_t)GRIPPER_OPEN_DEG) {
        g_pick_phase=4; pick_action=PICK_CLOSE;
        servo_target=(uint8_t)GRIPPER_CLOSE_DEG; servo_sweep=1;
        delay_ms=FAST_GRIP_SETTLE_MS; return 0;
    }
    if((c==148 || c==134) && !pick_loaded &&
        (g_pick_phase==2 || g_pick_phase==3) &&
        g_angle==(uint32_t)GRIPPER_OPEN_DEG) {
        g_pick_phase=4; pick_action=PICK_RETRACT;
        return pick_step();
    }
    if(c==149 && g_pick_phase==5 && pick_loaded && g_pick_stage==0 && !g_yaw) {
        g_pick_phase=6; pick_action=PICK_OPEN_HOME;
        servo_target=(uint8_t)GRIPPER_OPEN_DEG; servo_sweep=1;
        delay_ms=FAST_GRIP_SETTLE_MS; return 0;
    }
    return 2;
}

static uint32_t run(uint32_t c)
{
#if BENCH_ENABLE_LEGACY_CMDS
    uint32_t id, old_save=pending_save;
    pending_save=0;
#endif
    int next;
    ArmJointsDeg_t pose={0,0,90};
#if BENCH_ENABLE_LEGACY_CMDS
    if(c>=135 && c<=137) return recovery_run(c);
#endif
    if(g_rec_active) return 2;
    if((c>=140 && c<=149) || (c==134 && g_pick_phase)) return pick_run(c);
    if(g_pick_phase) return 2;
    if(c==134) {
        uint32_t e;
        if(g_return_active) return 2;
        g_return_active=1;
        e=auto_return_step();
        if(e) g_return_active=0;
        return e;
    }
    if(g_return_active) return 2;
#if BENCH_ENABLE_LEGACY_CMDS
    if(c>=130 && c<=133) return cp2_motion(c);
    if(g_cp2_active) return 2;
    if(c>=120 && c<=125) return preview_cp2(c);
    if((c>=50 && c<=54) || (c>=100 && c<=115)) return 8;
    if(c==114 || c==115) return combo_group_start(c);
    if(c>=100 && c<=113) return combo_run(c);
    if(g_combo_stage) return 2;
    if(c>=80 && c<=86) {
        if(g_axis || path || g_yaw) return 2;
        if(c==80 && !servo) {
            Arm_Gripper_Init(&htim3,TIM_CHANNEL_1);
            g_angle=90;
            servo=1;
        } else if(c==81 && servo && g_angle>25) {
            --g_angle;
            Arm_Gripper_SetAngle((float)g_angle);
        } else if(c==82 && servo && g_angle<120) {
            ++g_angle;
            Arm_Gripper_SetAngle((float)g_angle);
        } else if(c==84 && servo && g_angle==90) {
            servo_target=30U;
            servo_sweep=1;
        } else if(c==85 && servo) {
            servo_target=(uint8_t)GRIPPER_OPEN_DEG;
            servo_sweep=1;
        } else if(c==86 && servo && g_angle==(uint32_t)GRIPPER_OPEN_DEG) {
            servo_target=(uint8_t)GRIPPER_CLOSE_DEG;
            servo_sweep=1;
        } else if(c==83 && servo) {
            Arm_Gripper_Relax();
            servo=0;
            g_angle=0;
        } else return 5;
        delay_ms=400;
        return 0;
    }
#endif
    if(servo) return 5;
    if(c==40) {
        /* User must first verify all actual axes are close to saved zero. */
        if(g_ready || g_axis || path || level || g_yaw || g_combo_stage) return 2;
        g_home=0;
        quick_home_start(3);
        return 0;
    }
#if BENCH_ENABLE_LEGACY_CMDS
    if(c==11 || c==21 || c==31 || c==12 || c==22 || c==32) {
        id=c/10U;
        if(g_ready) return 2;
        if(c%10U==1) {
            if(g_axis) return 2;
            Emm_V5_En_Control((uint8_t)id,true,false);
            HAL_Delay(60);
            Arm_Stepper_JogSingleDeg((uint8_t)id,2.0f,15);
            g_axis=id;
            g_home &= ~(1U<<(id-1U));
        } else {
            if(g_axis!=id) return 2;
            Arm_Stepper_JogSingleDeg((uint8_t)id,-2.0f,15);
            g_axis=0;
            g_pairs |= 1U<<(id-1U);
        }
        delay_ms=1200;
        return 0;
    }
    if(c==90 || c==937) {
        if(g_pairs!=7 || g_axis || g_ready || g_home || g_saved) return 3;
        if(c==90) {
            pending_save=1;
            save_time=HAL_GetTick();
            delay_ms=600;
        } else {
            if(!old_save || HAL_GetTick()-save_time>30000U) return 3;
            Arm_Stepper_SaveAllZero();
            if(!Emm_TxFailed()) g_saved=1;
            delay_ms=1500;
        }
        return 0;
    }
    if(c>=41 && c<=43) {
        id=c-40U;
        if(g_ready || g_axis!=id || g_pairs!=7) return 2;
        Emm_V5_Origin_Modify_Params((uint8_t)id,false,EMM_ORIGIN_NEAR,
            EMM_DIR_CW,15,ARM_HOME_TIMEOUT_MS,ARM_HOME_SL_VEL_RPM,
            id==1 ? ARM_HOME_SL_MA_ROT : (id==2 ? ARM_HOME_SL_MA_LOW : ARM_HOME_SL_MA_HIGH),
            ARM_HOME_SL_MS,false);
        HAL_Delay(25);
        Emm_V5_Origin_Trigger_Return((uint8_t)id,EMM_ORIGIN_NEAR,false);
        g_axis=0;
        g_home |= 1U<<(id-1U);
        delay_ms=ARM_HOME_TIMEOUT_MS+500U;
        return 0;
    }
#endif
    if(c==49) {
        if(g_ready || g_home!=7 || g_axis) return 4;
        zero_axis=1U;
        Emm_V5_Reset_CurPos_To_Zero(zero_axis);
        delay_ms=10U;
        return 0;
    }
    if(!g_ready) return 4;
#if BENCH_ENABLE_LEGACY_CMDS
    if(c>=50 && c<=54 && !g_yaw) {
        next=(int)c-50;
        if(next==path || next>path+1 || next<path-1) return 2;
        if(!Arm_Stepper_MoveXYZ(0,target_yz[next][0],target_yz[next][1],20,ARM_DEFAULT_ACC)) return 6;
        path=next;
        delay_ms=2500;
        return 0;
    }
#endif
    if(!path && (c==65 || c==75)) {
        /* Direct single-move +/-90 deg base rotation from 0 deg. */
        if(g_yaw!=0 || level!=0) return 2;
        next=(c==65) ? 90 : -90;
        pose.rot_deg=(float)next;
        if(!Arm_Stepper_MoveJointsSync(pose,FAST_YAW_VEL_RPM,FAST_YAW_ACC)) return 6;
        delay_ms=yaw_wait_ms(0.0f,(float)next,FAST_YAW_VEL_RPM);
        level=4;
        g_yaw=next;
        return 0;
    }
    if(!path && (c==60 || (c>=61 && c<=64) || (c>=71 && c<=74))) {
        if((int)(c%10U)>level+1 || (int)(c%10U)<level-1) return 2;
        next=angle[c%10U]*(c>=71 ? -1 : 1);
        if(next==g_yaw || next-g_yaw>30 || g_yaw-next>30 ||
           (g_yaw*next<0) || ((g_yaw==0 && next!=10 && next!=-10))) return 2;
        pose.rot_deg=(float)next;
        if(!Arm_Stepper_MoveJointsSync(pose,FAST_YAW_VEL_RPM,FAST_YAW_ACC)) return 6;
        delay_ms=yaw_wait_ms((float)g_yaw,(float)next,FAST_YAW_VEL_RPM);
        level=(int)(c%10U);
        g_yaw=next;
        return 0;
    }
    return 1;
}

void Bench_Service(void)
{
    uint32_t now=HAL_GetTick(), c=g_cmd;
    if(c) g_cmd=0;
    if(Mission_OwnsArm() && c!=99U) c=Mission_TakeArmCommand();
    if(g_state==3) return;
    if(c==99 || Offline_KeyStop()) {
        stop(99);
        return;
    }
    if(!g_state) {
        if(now-boot>=150U) g_state=1;
        return;
    }
    if(g_state==2) {
        if(quick_home_axis || zero_axis) {
            if(now-started>=delay_ms) {
                if(quick_home_axis) service_home();
                else service_zero();
            }
            return;
        }
        if(servo_sweep) {
            if(g_angle!=servo_target) {
                if(now-started>=(g_pick_phase ? FAST_GRIP_STEP_MS : 100U)) {
                    if(g_angle>servo_target) --g_angle;
                    else ++g_angle;
                    Arm_Gripper_SetAngle((float)g_angle);
                    started=HAL_GetTick();
                }
            } else if(now-started>=(g_pick_phase ? FAST_GRIP_SETTLE_MS : 400U)) {
                servo_sweep=0;
                finish_timed_command();
            }
            return;
        }
        if(now-started>=delay_ms) finish_timed_command();
        return;
    }
    if(!c) return;
    g_state=2;
    g_last=c;
    g_error=run(c);
    started=HAL_GetTick();
    if(Emm_TxFailed()) { stop(7); return; }
    if(g_error) g_state=1;
}

