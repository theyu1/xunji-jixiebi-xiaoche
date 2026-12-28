/* Single power-on run for the PB10 transmit-only field installation.
 * Start only from a verified empty, near-home pose. A timed sequence
 * cannot verify physical arrival or detect a disconnected stepper bus. */
#include "offline.h"
#include "main.h"
#include "line_follow.h"
#include "line_sensor.h"
#include "track_uart.h"
#include "wheel_feedback.h"

extern volatile uint32_t g_cmd,g_home,g_ready,g_state,g_error,g_last,g_axis;
extern volatile int32_t g_yaw;
extern volatile uint32_t g_mission_cmd,g_mission_state,g_mission_fault;
extern volatile uint32_t g_pick_phase,g_rec_active,g_return_active,g_cp2_active,g_combo_stage,g_angle;
volatile uint32_t g_offline_phase,g_offline_fault,g_offline_status;
volatile uint32_t g_boot_reset_flags,g_home_elapsed_ms,g_start_elapsed_ms;
static uint32_t entered,boot_at,window_at,last_reconfig;
static volatile uint8_t stop_edge;

enum { BOOT=0, HOMING=1, WAIT_BOX=2, ZEROING=3, COUNTDOWN=4,
       RUNNING=5, STARTING=6, FAULTED=99 };
enum { BOOT_LIMIT=10000U, HOME_LIMIT=5000U, ZERO_LIMIT=1500U,
       WINDOW=15000U, COUNT_MS=150U, LAUNCH_LIMIT=1500U, REQUALIFY_LIMIT=5000U };
/* Idle camera tokens in 0x80..0xbf report progress, 0xc0+n reports fault n. */
enum { POWER=0x80, AXIS1, AXIS2, AXIS3, ZERO, ENCODER, LINK, BLACK,
       HOLD_STILL, GO_3, GO_2, GO_1, LAUNCH, CP1, CP2, WORK, LOAD };

void Offline_KeyEdge(void) { stop_edge=1U; }
uint8_t Offline_KeyStop(void) {
    return stop_edge || HAL_GPIO_ReadPin(KEY_HOME_GPIO_Port,KEY_HOME_Pin)==GPIO_PIN_SET;
}
static void enter(uint32_t phase,uint32_t status) {
    g_offline_phase=phase;
    g_offline_status=status;
    entered=HAL_GetTick();
}
/* Report the original latched fault even after the stop command. The
 * previous LCD program still shows the same numeric STOP identifier. */
static uint32_t chassis_code(void) {
    uint32_t code=g_wheels.stop_code, wheel=g_wheels.fault_motor;
    if(code==1U) return 15U;
    if(code==4U) return 16U;
    if(code==5U) return 17U;
    if(code==6U) return 18U;
    if(code==7U) return 19U;
    if(code==2U && wheel>=1U && wheel<=4U) return 20U+wheel;
    if(code==3U && wheel>=1U && wheel<=4U) return 30U+wheel;
    if(code>=101U && code<=105U) return code-60U;
    return 3U;
}
static void fail(uint32_t reason) {
    if(g_offline_phase==FAULTED) return;
    g_offline_fault=reason;
    enter(FAULTED,0xc0U+reason);
    stop_edge=1U;
    g_cmd=99U;
    g_mission_cmd=99U;
    WheelFeedback_Trip(reason==1U ? 9U : 10U,0U);
    Track_SetEnabled(0U);
}
static uint8_t quiet(void) {
    return g_wheels.valid && g_wheels.age_ms<=WHEEL_FEEDBACK_FRESH_MS &&
           g_wheels.quiet>=WHEEL_FEEDBACK_QUIET_NEED && !g_wheels.moving && !g_wheels.fault;
}
/* Diagnostic codes preserve fail-closed behavior; old headless K230 prints token. */
static uint32_t wheel_not_ready(void) {
    if (g_wheels.reason == WF_RX_ERROR || g_wheels.reason == WF_JUMP ||
        (!g_wheels.seq && (g_wheels.rx_errors || g_wheels.rx_overflows))) return 48U;
    if (!g_wheels.seq) return 46U; /* no MAll frame */
    if (g_wheels.reason == WF_STALE || g_wheels.age_ms > WHEEL_FEEDBACK_FRESH_MS) return 47U;
    if (g_wheels.moving || g_wheels.reason == WF_MOVING) return 49U;
    return 50U; /* new frames, but no complete stable qualification */
}
static uint32_t postconfig_not_ready(uint32_t why){
    if(why==LINK)return 56U;
    if(why==BLACK)return 57U;
    if(g_wheels.reason==WF_RX_ERROR || g_wheels.reason==WF_JUMP ||
       g_wheels.postconfig_errors != g_wheels.rx_errors+g_wheels.rx_overflows)return 53U;
    if(g_wheels.seq==g_wheels.postconfig_seq)return 51U;
    if(g_wheels.reason==WF_STALE || g_wheels.age_ms>WHEEL_FEEDBACK_FRESH_MS)return 52U;
    if(g_wheels.moving || g_wheels.reason==WF_MOVING)return 54U;
    return 55U;
}
static uint8_t clean_arm(void) {
    return g_state==1U && !g_axis && !g_error && !g_yaw && !g_angle &&
           !g_pick_phase && !g_rec_active && !g_return_active &&
           !g_cp2_active && !g_combo_stage && !g_cmd;
}
static uint32_t wait_reason(uint32_t now) {
    const TrackUart_Stats_t *track=TrackUart_GetStats();
    if(!g_wheels.valid || g_wheels.age_ms>WHEEL_FEEDBACK_FRESH_MS) return ENCODER;
    if(!quiet()) return HOLD_STILL;
    if(!TrackUart_IsOnline() || !track->rx_frames ||
       now-track->last_frame_ms>80U) return LINK;
    if(!LineSensor_GetState()->all_black || track->raw_mask!=0xffU) return BLACK;
    return 0U;
}
uint8_t Offline_AllowStart(void) {
    return g_offline_phase==STARTING && !Offline_KeyStop() &&
           !wait_reason(HAL_GetTick()) && !Track_GetStatus()->work_fault &&
           clean_arm() && g_home==7U && g_ready && g_last==49U;
}
uint8_t Offline_Status(void) {
    if(g_offline_phase==RUNNING) {
        if(g_mission_state==1U) return CP1;
        if(g_mission_state==8U) return CP2;
        if(g_mission_state==16U || g_mission_state==18U) return LOAD;
        return WORK;
    }
    return (uint8_t)g_offline_status;
}

void Offline_Init(void) {
    boot_at=HAL_GetTick();
    last_reconfig=boot_at;
    enter(BOOT,POWER);
    /* Only a cold power-on can arm. Never resume on reset, watchdog or debug restart. */
    g_boot_reset_flags=RCC->CSR;
    __HAL_RCC_CLEAR_RESET_FLAGS();
    if(Offline_KeyStop()) fail(1U);
    else if(!(g_boot_reset_flags & RCC_CSR_PORRSTF) ||
            (g_boot_reset_flags & (RCC_CSR_IWDGRSTF | RCC_CSR_WWDGRSTF |
                                   RCC_CSR_SFTRSTF | RCC_CSR_LPWRRSTF))) fail(2U);
}

void Offline_Service(void) {
    uint32_t now=HAL_GetTick(),phase=g_offline_phase,dt=now-entered,why;
    if(phase==FAULTED) return;
    if(Offline_KeyStop()) { fail(1U); return; }
    if(g_wheels.fault || Track_GetStatus()->work_fault) { fail(chassis_code()); return; }
    if(g_mission_state==99U) {
        uint32_t m=g_mission_fault;
        fail(m>=2U && m<=7U ? 56U+m:4U);
        return;
    }
    if(g_state==3U || g_error) { fail(g_error==7U ? 5U:6U); return; }
    if(phase!=RUNNING && phase!=STARTING &&
       (g_mission_state || g_mission_cmd || Track_IsEnabled() || g_wheels.started)) {
        fail(7U); return;
    }
    switch(phase) {
    case BOOT:
        if(dt>=BOOT_LIMIT) { fail(wheel_not_ready()); break; }
        if(!g_state) break; /* Bench_Init power stabilization */
        if(!quiet()) {
            g_offline_status=g_wheels.valid ? HOLD_STILL:ENCODER;
            /* True V4 sends full config a second time after driver power is stable.
               It must happen BEFORE homing eligibility if the board starts late.
               No nonzero PWM, no arm commands; never reconfigure while travelling. */
            if(!g_wheels.valid && !g_wheels.moving &&
               g_wheels.preflight_reconfigs<2U && now-last_reconfig>=1500U){
                last_reconfig=now;
                if(YahboomMotor_StopAll()!=HAL_OK){fail(18U);break;}
                if(Offline_KeyStop()){fail(1U);break;}
                if(YahboomMotor_Reconfigure()!=HAL_OK){fail(18U);break;}
                if(Offline_KeyStop()){fail(1U);break;}
                WheelFeedback_PreflightReset();
            }
            break;
        }
        if(!clean_arm() || g_home || g_ready) { fail(6U); break; }
        enter(HOMING,AXIS3);
        g_cmd=40U;
        break;
    case HOMING:
        if(!quiet()) { fail(9U); break; }
        if(dt>=HOME_LIMIT) { fail(10U); break; }
        if(g_axis>=1U && g_axis<=3U) g_offline_status=POWER+g_axis;
        if(g_state==1U && g_last==40U) {
            if(!clean_arm() || g_home!=7U || g_ready) { fail(6U); break; }
            g_home_elapsed_ms=dt;
            enter(ZEROING,ZERO);
            g_cmd=49U; /* runtime counters only, no permanent zero storage */
        }
        break;
    case ZEROING:
        if(!quiet()) { fail(9U); break; }
        if(dt>=ZERO_LIMIT) { fail(11U); break; }
        if(g_state==1U && g_last==49U) {
            if(!clean_arm() || g_home!=7U || !g_ready) { fail(11U); break; }
            window_at=now;
            enter(WAIT_BOX,BLACK);
        }
        break;
    case WAIT_BOX:
    case COUNTDOWN:
        if(!clean_arm() || !g_ready || g_home!=7U || g_last!=49U) { fail(6U); break; }
        why=wait_reason(now);
        /* Never leave a delayed start armed indefinitely. A transient bad
           frame only restarts the countdown, never the arm sequence. */
        if(now-window_at>=WINDOW) {
            fail(why==LINK ? 12U : (why==ENCODER || why==HOLD_STILL ? wheel_not_ready() : 13U));
        } else if(why) {
            enter(WAIT_BOX,why);
        } else if(phase==WAIT_BOX) {
            enter(COUNTDOWN,GO_3);
        } else if(dt>=COUNT_MS) {
            enter(STARTING,LAUNCH);
            g_mission_cmd=2U;
        } else g_offline_status=GO_3+dt/1000U;
        break;
    case STARTING:
        if(g_mission_fault || (g_mission_state && g_mission_state!=1U)){fail(14U);break;}
        if(g_wheels.started && g_wheels.launch_count && g_mission_state==1U && Track_IsEnabled()){
            g_start_elapsed_ms=now-boot_at;
            enter(RUNNING,CP1);
        }else if(g_launch_requalifying){
            /* Mission TO_CP1 may only wait: no arm activity until physical station hold.
               Bus reconfiguration can reset cadence/counters; do not fault on a
               transient incomplete frame, and never drive during this state. */
            if(!clean_arm() || g_home!=7U || !g_ready || g_last!=49U){fail(6U);break;}
            g_offline_status=0x91U;
            why=wait_reason(now);
            if(now-g_launch_requalify_ms>=REQUALIFY_LIMIT)fail(postconfig_not_ready(why));
        }else if(dt>=LAUNCH_LIMIT || !Offline_AllowStart())fail(14U);
        break;
    case RUNNING:
        if(!g_mission_state || !g_wheels.started) fail(14U);
        break;
    default: fail(7U); break;
    }
}
