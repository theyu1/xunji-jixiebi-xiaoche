#include "mission.h"
#include "offline.h"
#include "usart.h"
#include "line_follow.h"
#include "wheel_feedback.h"
#include <string.h>

extern volatile uint32_t g_cmd,g_state,g_error,g_last,g_ready,g_home,g_angle;
extern volatile int32_t g_yaw;
extern volatile uint32_t g_cp2_active,g_rec_active,g_return_active,g_pick_phase,g_pick_slot,g_combo_stage;

/* Car 1 mode: CP1 turns LEFT (-90 deg) only to scan QR; CP2 turns to opposite
   side (+90 deg) and moves chassis forward/backward by K230 dx until centered,
   then grasps straight-on at (+330, 0, 10). Set to 0 to restore right-first scan. */
#define MISSION_CAR1_LEFT_ONLY      1U
#define CP2_ALIGN_DEADBAND_PX       22     /* Centered tolerance (+/-22 px ~= +/-15 mm, matches soft gripper) */
#define CP2_ALIGN_RECHECK_PX        32     /* Post-brake recheck tolerance (+/-32 px) */
#define CP2_ALIGN_PULSE_THRESH_PX   65     /* <=65 px uses crisp pulse-and-settle micro-jog */
#define CP2_ALIGN_FAR_THRESH_PX     120    /* >120 px uses slightly faster creep */
#define CP2_ALIGN_FAST_PWM          330    /* Far creep PWM (permille) */
#define CP2_ALIGN_MID_PWM           290    /* Medium creep PWM (permille) */
#define CP2_ALIGN_JOG_PWM           290    /* Micro-jog pulse PWM (enough to break 2x static friction) */
#define CP2_ALIGN_SWEEP_PWM         290    /* Search sweep PWM when block not yet in view */
#define CP2_ALIGN_JOG_ON_MS         130U   /* Micro-jog drive pulse duration */
#define CP2_ALIGN_JOG_OFF_MS        150U   /* Micro-jog settle pause for blur-free vision */
#define CP2_ALIGN_SWEEP_MM          140    /* Forward/backward search sweep range (mm) */
#define CP2_ALIGN_SWEEP_STEP_MS     1800U  /* Time fallback per sweep leg */
#define CP2_ALIGN_TIMEOUT_MS        15000U /* Total CP2 find + align timeout */
#define CP2_ALIGN_SIGN              1      /* Flip to -1 if camera image horizontal axis is inverted */

/* Mission command: 1 supervised, 2 automatic (only after field acceptance).
   Supervised: 3 descend at hover; 4 grip at target; 5 release supported
   load at the final home pose. 99 emergency stop. Only Offline_Service may start the field run. */
volatile uint32_t g_mission_cmd,g_mission_state,g_mission_fault;
volatile MissionFaultSnapshot g_mission_diag;
volatile uint32_t g_mission_color,g_mission_slot,g_mission_auto;
volatile int32_t g_mission_scan_side,g_mission_pick_side;
volatile int16_t g_mission_x,g_mission_y,g_mission_z;
volatile uint32_t g_camera_frames,g_camera_bad,g_camera_stable,g_camera_mode;
volatile uint32_t g_align_phase;
static uint32_t arm_command,arm_wait,entered,tx_at,rx_at,mode_frames;
static uint8_t token,seq,got_seq,last_color,turn_index;
static uint8_t cam_seen,align_ok_frames,align_sweep_dir,align_jog_on;
static uint32_t align_last_seen_ms,align_jog_at,align_last_frame,align_sweep_at;
static volatile uint8_t octet,head,tail,overrun;
static volatile uint8_t ring[128];
static uint8_t frame[15],used;

enum { IDLE=0, TO_CP1=1, TURN_QR_R=2, QR_R=3, QR_RETURN_RETRY=4,
       TURN_QR_L=5, QR_L=6, QR_RETURN=7, TO_CP2=8, TURN_CP2=9,
       ALIGN_BLOCK=10, APPROACH=11, HOVER_WAIT=12, DESCEND=13,
       GRIP_WAIT=14, RETURN_LOAD=15, HOLD=16, RELEASE=17, COMPLETE=18,
       ALIGN_SETTLE=19, FAULT=99 };

static uint16_t crc(const uint8_t *p,uint32_t n)
{
    uint16_t c=0xffffU; uint32_t i;
    while(n--) {
        c^=(uint16_t)(*p++ << 8);
        for(i=0;i<8U;i++) c=(uint16_t)((c<<1)^((c&0x8000U)?0x1021U:0U));
    }
    return c;
}
static int16_t word(uint32_t k)
{
    return (int16_t)((uint16_t)frame[k] | ((uint16_t)frame[k+1U]<<8));
}
static int32_t iabs32(int32_t v)
{
    return v<0 ? -v : v;
}

static void rx_arm(void)
{
    if(huart1.RxState==HAL_UART_STATE_READY)
        (void)HAL_UART_Receive_IT(&huart1,(uint8_t*)&octet,1);
}
void Mission_Rx(void)
{
    uint8_t next=(uint8_t)((head+1U)&127U);
    if(next==tail) overrun=1;
    else { ring[head]=octet; head=next; }
    rx_arm();
}
void Mission_RxError(void) { overrun=1; rx_arm(); }

static void camera(uint8_t mode)
{
    g_camera_mode=mode;
    ++token;
    got_seq=0; last_color=0; cam_seen=0;
    g_camera_stable=0; mode_frames=0;
    rx_at=HAL_GetTick(); tx_at=rx_at-180U;
    used=0; tail=head; overrun=0;
}
static void enter(uint32_t state)
{
    g_mission_state=state; entered=HAL_GetTick();
}
static void fault(uint32_t reason)
{
    uint32_t i;
    if(g_mission_state==FAULT) return;
    /* Must precede Track_SetEnabled, camera(0), arm stop and Offline fail:
       those actions overwrite the very state needed to diagnose the fault. */
    if(!g_mission_diag.valid){
        g_mission_diag.reason=reason;
        g_mission_diag.state=g_mission_state;
        g_mission_diag.station=g_station_wait;
        g_mission_diag.arm_state=g_state;
        g_mission_diag.ready=g_ready;
        g_mission_diag.wheel_valid=g_wheels.valid;
        g_mission_diag.quiet=g_wheels.quiet;
        g_mission_diag.moving=g_wheels.moving;
        g_mission_diag.camera_mode=g_camera_mode;
        g_mission_diag.turn_index=turn_index;
        g_mission_diag.motion_mask=g_wheels.motion_mask;
        g_mission_diag.last=g_last;
        g_mission_diag.error=g_error;
        g_mission_diag.yaw=g_yaw;
        g_mission_diag.camera_frames=g_camera_frames;
        g_mission_diag.age_ms=g_wheels.age_ms;
        g_mission_diag.camera_stable=g_camera_stable;
        g_mission_diag.arm_wait=arm_wait;
        g_mission_diag.arm_command=arm_command;
        g_mission_diag.home=g_home;
        for(i=0U;i<4U;i++)g_mission_diag.cps[i]=g_wheels.cps[i];
        g_mission_diag.elapsed_ms=HAL_GetTick()-entered;
        g_mission_diag.wheel_seq=g_wheels.seq;
        g_mission_diag.valid=1U;
    }
    g_mission_fault=reason;
    Track_EndCp2Align();
    Track_SetEnabled(0U);
    arm_command=99U;
    arm_wait=0;
    camera(0);
    enter(FAULT);
}
uint8_t Mission_OwnsArm(void)
{
    return g_mission_state!=IDLE;
}
uint32_t Mission_TakeArmCommand(void)
{
    uint32_t c=arm_command;
    arm_command=0;
    return c;
}
void Mission_Init(void)
{
    camera(0);
    rx_arm();
}

/* Extra read-only record only after a latched chassis stop. The existing
   7-byte command is unchanged. BB 67, token, source code, phase, mask,
   elapsed ms (u32 LE), four signed CPS (i16 LE), CRC16 LE. */
static void send_stop_record(uint8_t status)
{
    uint8_t d[20]={0xbb,0x67};
    uint32_t i;
    uint16_t c;
    d[2]=status;
    d[3]=(uint8_t)g_wheels.stop_code;
    d[4]=(uint8_t)g_wheels.stop_phase;
    d[5]=(uint8_t)g_wheels.stop_mask;
    for(i=0U;i<4U;i++) {
        uint16_t v=(uint16_t)g_wheels.last_cps[i];
        d[6U+i]=(uint8_t)(g_wheels.stop_ms>>(8U*i));
        d[10U+2U*i]=(uint8_t)v;
        d[11U+2U*i]=(uint8_t)(v>>8);
    }
    c=crc(d+2,16U);
    d[18]=(uint8_t)c;
    d[19]=(uint8_t)(c>>8);
    (void)HAL_UART_Transmit(&huart1,d,20,5);
}
static void diag16(uint8_t *d,uint16_t v){d[0]=(uint8_t)v;d[1]=(uint8_t)(v>>8);}
static void diag32(uint8_t *d,uint32_t v){uint32_t i;for(i=0U;i<4U;i++)d[i]=(uint8_t)(v>>(8U*i));}
static void send_mission_record(uint8_t status)
{
    uint8_t d[48]={0xbb,0x68};
    uint32_t i;
    uint32_t age=g_mission_diag.age_ms;
    d[2]=status;
    d[3]=(uint8_t)g_mission_diag.reason;
    d[4]=(uint8_t)g_mission_diag.state;
    d[5]=(uint8_t)g_mission_diag.station;
    d[6]=(uint8_t)g_mission_diag.arm_state;
    d[7]=(uint8_t)g_mission_diag.ready;
    d[8]=(uint8_t)g_mission_diag.wheel_valid;
    d[9]=(uint8_t)g_mission_diag.quiet;
    d[10]=(uint8_t)g_mission_diag.moving;
    d[11]=(uint8_t)g_mission_diag.camera_mode;
    d[12]=(uint8_t)g_mission_diag.turn_index;
    d[13]=(uint8_t)g_mission_diag.motion_mask;
    diag16(d+14,(uint16_t)g_mission_diag.last);
    diag16(d+16,(uint16_t)g_mission_diag.error);
    diag16(d+18,(uint16_t)g_mission_diag.yaw);
    diag32(d+20,g_mission_diag.camera_frames);
    diag16(d+24,(uint16_t)(age>65535U?65535U:age));
    d[26]=(uint8_t)g_mission_diag.camera_stable;
    d[27]=(uint8_t)g_mission_diag.arm_wait;
    d[28]=(uint8_t)g_mission_diag.arm_command;
    d[29]=(uint8_t)g_mission_diag.home;
    for(i=0U;i<4U;i++)diag16(d+30U+2U*i,(uint16_t)g_mission_diag.cps[i]);
    diag32(d+38,g_mission_diag.elapsed_ms);
    diag32(d+42,g_mission_diag.wheel_seq);
    diag16(d+46,crc(d+2,44U));
    /* Only when already faulted/locked; the record is read-only. */
    (void)HAL_UART_Transmit(&huart1,d,48,10);
}
static void send_camera(uint32_t now)
{
    uint8_t b[7]={0xbb,0x66,0,0,0,0,0};
    uint16_t c;
    if(now-tx_at<180U) return;
    tx_at=now;
    b[2]=(uint8_t)g_camera_mode;
    b[3]=(g_camera_mode>=4U)?(uint8_t)g_mission_color:0U;
    /* Idle commands carry read-only progress. Modes 1/2/4/5 keep the
       normal request token, color and CRC used by the K230. */
    b[4]=g_camera_mode ? token : Offline_Status();
    c=crc(b+2,3);
    b[5]=(uint8_t)c; b[6]=(uint8_t)(c>>8);
    if(HAL_UART_Transmit(&huart1,b,7,5)!=HAL_OK && g_camera_mode) fault(2);
    if(!b[2] && b[4]>=0xcfU && g_wheels.stop_code) send_stop_record(b[4]);
    if(!b[2] && g_mission_state==FAULT && g_mission_diag.valid &&
       (b[4]==0xc4U || b[4]>=250U)) send_mission_record(b[4]);
}
static void accept(uint32_t now)
{
    uint8_t m=frame[2],c=frame[3],t=frame[4],q=frame[5],st=frame[6];
    int16_t x=word(7),y=word(9),z=word(11);
    if(!m || m!=g_camera_mode || t!=token) return;
    if(got_seq && q==seq) return;
    if(got_seq && (q!=(uint8_t)(seq+1U) || now-rx_at>450U)) g_camera_stable=0;
    if(st>1U || c>3U || ((m<=2U) && ((st==1U)!=(c!=0U))) ||
       ((m>=4U) && c!=g_mission_color)) {
        ++g_camera_bad; g_camera_stable=0; return;
    }
    seq=q; got_seq=1; rx_at=now; ++mode_frames; ++g_camera_frames;
    if(st==0U) { cam_seen=0; g_camera_stable=0; return; }
    if(m>=4U) {
        /* Color visual-servo mode: x=dx (px from REF_CX), y=dy (px), z=blob width (px). */
        if(x<-400 || x>400 || y<-300 || y>300 || z<=0 || z>640) {
            ++g_camera_bad; cam_seen=0; g_camera_stable=0; return;
        }
        g_mission_x=x; g_mission_y=y; g_mission_z=z;
        cam_seen=1;
        align_last_seen_ms=now;
        if(g_camera_stable<5U) ++g_camera_stable;
        return;
    }
    if(x || y || z) { ++g_camera_bad; g_camera_stable=0; return; }
    if(last_color!=c) g_camera_stable=0;
    last_color=c;
    if(g_camera_stable<5U) ++g_camera_stable;
}
static void poll_camera(uint32_t now)
{
    uint8_t b;
    if(overrun) {
        overrun=0; used=0; tail=head;
        ++g_camera_bad; g_camera_stable=0;
    }
    while(tail!=head) {
        b=ring[tail]; tail=(uint8_t)((tail+1U)&127U);
        if(used==0U && b!=0xaaU) continue;
        if(used==1U && b!=0x55U) { used=(b==0xaaU)?1U:0U; continue; }
        frame[used++]=b;
        if(used==15U) {
            if(crc(frame+2,11)==(uint16_t)((uint16_t)frame[13]|((uint16_t)frame[14]<<8)))
                accept(now);
            else { ++g_camera_bad; g_camera_stable=0; }
            used=0;
        }
    }
    if(now-rx_at>450U) { cam_seen=0; g_camera_stable=0; }
}
static uint8_t quiet(void)
{
    return WheelFeedback_Quiet();
}
static uint8_t arm_idle(void)
{
    if(arm_command || g_state==2U) return 0;
    if(g_state!=1U || !g_ready || (arm_wait && (g_last!=arm_wait || g_error))) {
        fault(3); return 0;
    }
    arm_wait=0;
    return 1;
}
static void arm_send(uint32_t c)
{
    if(!arm_command && !arm_wait && g_state==1U) {
        arm_wait=c;
        arm_command=c;
    }
}
static void begin_turn(uint32_t s)
{
    turn_index=0;
    enter(s);
}
static void turn(int side,uint32_t next,uint8_t mode)
{
    if(!arm_idle()) return;
    if(turn_index==0U) {
        /* Direct single-move +/-90 deg base rotation (65=+90, 75=-90). */
        arm_send(side>0 ? 65U : 75U);
        turn_index=1U;
    } else if(g_yaw==side*90) {
        camera(mode);
        enter(next);
    } else fault(4);
}
static void scan_ok(int side)
{
    g_mission_color=last_color;
    g_mission_scan_side=side;
    g_mission_pick_side=-side;
    camera(0);
    arm_send(134);
    enter(QR_RETURN);
}
static void start_cp2_align(uint32_t now)
{
    if(!Track_BeginCp2Align()) { fault(5); return; }
    align_ok_frames=0;
    align_sweep_dir=1; /* sweep forward first if block is initially out of FOV */
    align_jog_on=0;
    align_jog_at=now;
    align_sweep_at=now;
    align_last_seen_ms=now;
    align_last_frame=g_camera_frames;
    g_align_phase=0;
    enter(ALIGN_BLOCK);
}
static void service_cp2_align(uint32_t now)
{
    uint8_t fresh=(cam_seen && now-rx_at<=450U) ? 1U : 0U;
    uint8_t new_frame=(g_camera_frames!=align_last_frame) ? 1U : 0U;
    if(new_frame) align_last_frame=g_camera_frames;
    if(now-entered>CP2_ALIGN_TIMEOUT_MS) {
        Track_EndCp2Align();
        fault(7);
        return;
    }
    if(fresh) {
        int32_t fwd_err=(g_mission_pick_side>0) ? -(int32_t)g_mission_x : (int32_t)g_mission_x;
        int32_t abs_err;
        int16_t cmd=0;
        fwd_err *= CP2_ALIGN_SIGN;
        abs_err=iabs32(fwd_err);

        /* At chassis travel boundary: if close enough for soft gripper, proceed; else hold. */
        if((fwd_err>0 && g_cp2_align_mm>=TRACK_CP2_ALIGN_MAX_MM) ||
           (fwd_err<0 && g_cp2_align_mm<=-TRACK_CP2_ALIGN_MAX_MM)) {
            Track_SetCp2AlignSpeed(0);
            if(abs_err<=45) {
                if(new_frame && align_ok_frames<5U) ++align_ok_frames;
                if(align_ok_frames>=2U) {
                    Track_EndCp2Align();
                    g_align_phase=4;
                    enter(ALIGN_SETTLE);
                }
            } else {
                align_ok_frames=0;
            }
            return;
        }

        if(abs_err<=CP2_ALIGN_DEADBAND_PX) {
            /* Target centered in camera: stop wheels and confirm stability. */
            g_align_phase=0;
            align_jog_on=0;
            Track_SetCp2AlignSpeed(0);
            if(new_frame && align_ok_frames<5U) ++align_ok_frames;
            if(align_ok_frames>=2U) {
                Track_EndCp2Align();
                g_align_phase=4;
                enter(ALIGN_SETTLE);
            }
            return;
        }

        align_ok_frames=0;
        if(abs_err>CP2_ALIGN_PULSE_THRESH_PX) {
            /* Far off-center: smooth slow continuous creep toward target. */
            int16_t mag=(abs_err>CP2_ALIGN_FAR_THRESH_PX) ? CP2_ALIGN_FAST_PWM : CP2_ALIGN_MID_PWM;
            g_align_phase=1;
            align_jog_on=0;
            cmd=(fwd_err>0) ? mag : (int16_t)(-mag);
            Track_SetCp2AlignSpeed(cmd);
        } else {
            /* Near center: short crisp micro-jog pulse + settle pause to avoid overshoot. */
            g_align_phase=3;
            if(align_jog_on) {
                if(now-align_jog_at>=CP2_ALIGN_JOG_ON_MS) {
                    align_jog_on=0;
                    align_jog_at=now;
                    Track_SetCp2AlignSpeed(0);
                }
            } else if(now-align_jog_at>=CP2_ALIGN_JOG_OFF_MS) {
                align_jog_on=1;
                align_jog_at=now;
                cmd=(fwd_err>0) ? (int16_t)CP2_ALIGN_JOG_PWM : (int16_t)(-CP2_ALIGN_JOG_PWM);
                Track_SetCp2AlignSpeed(cmd);
            } else {
                Track_SetCp2AlignSpeed(0);
            }
        }
        return;
    }

    /* Target color not currently in view: wait briefly, then sweep forward/backward within +/-140 mm. */
    align_ok_frames=0;
    align_jog_on=0;
    if(now-align_last_seen_ms<450U) {
        align_sweep_at=now;
        Track_SetCp2AlignSpeed(0);
        return;
    }
    g_align_phase=2;
    if(align_sweep_dir==1) {
        if(g_cp2_align_mm>=CP2_ALIGN_SWEEP_MM || now-align_sweep_at>=CP2_ALIGN_SWEEP_STEP_MS) {
            align_sweep_dir=2;
            align_sweep_at=now;
            Track_SetCp2AlignSpeed(0);
        } else {
            Track_SetCp2AlignSpeed((int16_t)CP2_ALIGN_SWEEP_PWM);
        }
    } else if(align_sweep_dir==2) {
        if(g_cp2_align_mm<=-CP2_ALIGN_SWEEP_MM || now-align_sweep_at>=CP2_ALIGN_SWEEP_STEP_MS*2U) {
            align_sweep_dir=3;
            align_sweep_at=now;
            Track_SetCp2AlignSpeed(0);
        } else {
            Track_SetCp2AlignSpeed((int16_t)(-CP2_ALIGN_SWEEP_PWM));
        }
    } else {
        if(g_cp2_align_mm>=0 || now-align_sweep_at>=CP2_ALIGN_SWEEP_STEP_MS) {
            align_sweep_dir=1;
            align_sweep_at=now;
            Track_SetCp2AlignSpeed(0);
        } else {
            Track_SetCp2AlignSpeed((int16_t)CP2_ALIGN_SWEEP_PWM);
        }
    }
}

void Mission_Service(void)
{
    uint32_t now=HAL_GetTick(),c=g_mission_cmd,s=g_mission_state;
    if(c) g_mission_cmd=0;
    poll_camera(now);
    if(s==IDLE || s==FAULT) send_camera(now);
    if(s==IDLE) {
        if(c==1U || c==2U) {
            if(!Offline_AllowStart() || c!=2U) { g_mission_fault=1; return; }
            if(g_state!=1U || g_error || g_home!=7U || !g_ready || g_yaw || g_angle ||
               g_cp2_active || g_rec_active || g_return_active || g_pick_phase || g_combo_stage ||
               g_wheels.fault || !quiet()) { g_mission_fault=1; return; }
            g_mission_fault=0; g_mission_auto=(c==2U);
            Track_SetEnabled(1U);
            enter(TO_CP1);
        }
        return;
    }
    if(s==FAULT) return;
    if(c==99U || g_state==3U || g_wheels.fault ||
       Track_GetStatus()->work_fault) { fault(99); return; }
    send_camera(now);
    if(g_mission_state==FAULT) return;
    /* Arm work is permitted only with fresh stationary wheel feedback.
       During CP2 ALIGN_BLOCK/ALIGN_SETTLE, the arm stays safely at home height
       while the chassis aligns forward/backward; full standstill is re-verified
       before APPROACH starts. */
    if(((s>=TURN_QR_R && s<=QR_RETURN) || s==TURN_CP2 ||
        (s>=APPROACH && s<=RETURN_LOAD)) &&
       (!quiet() || g_station_wait!=(s<=QR_RETURN?1U:2U))) { fault(5); return; }
    if((s==ALIGN_BLOCK || s==ALIGN_SETTLE) && g_station_wait!=2U) { fault(5); return; }

    switch(s) {
    case TO_CP1:
        if(g_station_wait==1U && quiet()) {
#if MISSION_CAR1_LEFT_ONLY
            begin_turn(TURN_QR_L);
#else
            begin_turn(TURN_QR_R);
#endif
        }
        break;
    case TURN_QR_R: turn(1,QR_R,1); break;
    case QR_R:
        if(g_camera_stable>=3U && now-rx_at<=450U) scan_ok(1);
        else if(now-entered>6000U) {
            if(!mode_frames || now-rx_at>450U) { fault(2); break; }
            camera(0); arm_send(134); enter(QR_RETURN_RETRY);
        }
        break;
    case QR_RETURN_RETRY:
        if(arm_idle() && !g_yaw) begin_turn(TURN_QR_L);
        break;
    case TURN_QR_L: turn(-1,QR_L,2); break;
    case QR_L:
        if(g_camera_stable>=3U && now-rx_at<=450U) scan_ok(-1);
        else if(now-entered>6000U) {
            if(!mode_frames || now-rx_at>450U) fault(2);
            else fault(6);
        }
        break;
    case QR_RETURN:
        if(arm_idle() && !g_yaw) {
            if(!Track_ReleaseStation(1U)) { fault(5); break; }
            enter(TO_CP2);
        }
        break;
    case TO_CP2:
        if(g_station_wait==2U && quiet()) begin_turn(TURN_CP2);
        break;
    case TURN_CP2:
        if(!arm_idle()) break;
        if(turn_index==0U) {
            arm_send(g_mission_pick_side>0 ? 65U : 75U);
            turn_index=1U;
        } else if(g_yaw==g_mission_pick_side*90) {
            camera(g_mission_pick_side>0 ? 4U : 5U);
            start_cp2_align(now);
        } else fault(4);
        break;
    case ALIGN_BLOCK:
        service_cp2_align(now);
        break;
    case ALIGN_SETTLE:
        if(now-entered>2000U) { fault(5); break; }
        if(!quiet()) break;
        /* Wheels confirmed dead still: recheck alignment once before arm extends. */
        if(cam_seen && now-rx_at<=450U && iabs32((int32_t)g_mission_x)>CP2_ALIGN_RECHECK_PX &&
           iabs32(g_cp2_align_mm)<TRACK_CP2_ALIGN_MAX_MM) {
            start_cp2_align(now);
            break;
        }
        /* Straight-on center grasp: slot 5=(+330,0,10) right, slot 2=(-330,0,10) left. */
        g_mission_slot=(g_mission_pick_side>0) ? 5U : 2U;
        camera(0);
        arm_send(139U+g_mission_slot);
        enter(APPROACH);
        break;
    case APPROACH:
        if(arm_idle()) {
            if(g_pick_phase!=2U) fault(3);
            else enter(HOVER_WAIT);
        }
        break;
    case HOVER_WAIT:
        if((g_mission_auto || c==3U) && arm_idle()) {
            arm_send(146U); enter(DESCEND);
        }
        break;
    case DESCEND:
        if(arm_idle()) {
            if(g_pick_phase!=3U) fault(3);
            else enter(GRIP_WAIT);
        }
        break;
    case GRIP_WAIT:
        if((g_mission_auto || c==4U) && arm_idle()) {
            arm_send(147U); enter(RETURN_LOAD);
        }
        break;
    case RETURN_LOAD:
        if(arm_idle()) {
            if(g_pick_phase!=5U || g_yaw) fault(3);
            else { Track_SetEnabled(0U); enter(HOLD); }
        }
        break;
    case HOLD:
        if(c==5U && quiet() && arm_idle()) {
            arm_send(149U); enter(RELEASE);
        }
        break;
    case RELEASE:
        if(arm_idle()) {
            if(g_pick_phase) fault(3);
            else enter(COMPLETE);
        }
        break;
    case COMPLETE: break;
    default: fault(8); break;
    }
}
