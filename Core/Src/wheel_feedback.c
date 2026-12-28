#include "wheel_feedback.h"
#include "line_sensor.h"
#include "line_follow.h"
volatile WheelFeedback_Watch g_wheels;
static uint32_t prev[4],seq,stamp0,errs,started_at;
static uint8_t seeded;
static uint32_t driven_ms[4];
static uint32_t mag32(int32_t v) { return v<0 ? 0U-(uint32_t)v:(uint32_t)v; }
void WheelFeedback_Trip(uint32_t fault,uint32_t motor){
 unsigned i;
 if(g_wheels.fault) return;
 g_wheels.fault=fault; g_wheels.fault_motor=motor; g_wheels.stop_code=fault;
 g_wheels.stop_mask=LineSensor_GetState()->mask;
 g_wheels.stop_phase=Track_GetStatus()->route_phase;
 g_wheels.stop_ms=g_wheels.started?HAL_GetTick()-started_at:0U;
 for(i=0;i<4;i++){g_wheels.last_cps[i]=g_wheels.cps[i];g_wheels.last_pwm[i]=g_wheels.out_pwm[i];}
 g_wheels.last_reason=g_wheels.reason;g_wheels.last_seq=g_wheels.seq;
 g_wheels.last_age_ms=g_wheels.age_ms;g_wheels.last_quiet=g_wheels.quiet;
 g_wheels.valid=0; g_wheels.quiet=0; g_wheels.align_mode=0;
}
void WheelFeedback_Start(uint32_t now){
 g_wheels.started=1U;g_wheels.launch_count++;started_at=now;
 WheelFeedback_NewLeg();
}
void WheelFeedback_NewLeg(void){
 unsigned i;g_wheels.motion_mask=0;g_wheels.quiet=0;g_wheels.align_mode=0;
 for(i=0;i<4;i++){g_wheels.bad_ms[i]=0;driven_ms[i]=0;}
}
void WheelFeedback_SetAlignMode(uint8_t enable){
 unsigned i;
 g_wheels.align_mode=enable ? 1U : 0U;
 for(i=0;i<4;i++){g_wheels.bad_ms[i]=0;driven_ms[i]=HAL_GetTick();}
}
void WheelFeedback_Command(const int32_t pwm[4],uint32_t now){
 unsigned i;
 for(i=0;i<4;i++){
   if(mag32(pwm[i])<250U || mag32(g_wheels.out_pwm[i])<250U ||
      ((pwm[i]<0)!=(g_wheels.out_pwm[i]<0))){driven_ms[i]=now;g_wheels.bad_ms[i]=0;}
   g_wheels.out_pwm[i]=pwm[i];
   if(pwm[i])g_wheels.quiet=0;
 }
}
void WheelFeedback_PreflightReset(void){
 const YahboomMotor_Stats_t *s=YahboomMotor_GetStats();
 if(g_wheels.started || g_wheels.fault)return;
 seeded=0;seq=s->rx_frames;errs=s->rx_errors+s->rx_overflows;
 g_wheels.valid=0;g_wheels.quiet=0;g_wheels.reason=WF_QUALIFY;
 ++g_wheels.preflight_reconfigs;
}
void WheelFeedback_RequalifyAfterConfig(void){
 const YahboomMotor_Stats_t *s=YahboomMotor_GetStats();
 if(g_wheels.started || g_wheels.fault)return;
 seeded=0;seq=s->rx_frames;errs=s->rx_errors+s->rx_overflows;
 g_wheels.postconfig_seq=seq;g_wheels.postconfig_errors=errs;
 g_wheels.valid=0;g_wheels.quiet=0;g_wheels.moving=0;
 g_wheels.reason=WF_QUALIFY;
}
uint8_t WheelFeedback_Quiet(void){
 return g_wheels.valid && !g_wheels.fault && g_wheels.age_ms<=WHEEL_FEEDBACK_FRESH_MS &&
        g_wheels.quiet>=WHEEL_FEEDBACK_QUIET_NEED && !g_wheels.moving;
}
uint8_t WheelFeedback_Stationary(void){
 return WheelFeedback_Quiet() && g_wheels.motion_mask==15U;
}
void WheelFeedback_Update(const YahboomMotor_Stats_t *s,uint32_t stamp,uint32_t now){
 unsigned i; uint32_t dt,e=s->rx_errors+s->rx_overflows; uint8_t quiet=1U,moving=0;
 uint32_t stall_limit=g_wheels.align_mode ? WHEEL_FEEDBACK_ALIGN_STALL_MS : WHEEL_FEEDBACK_STALL_MS;
 uint32_t min_cps=g_wheels.align_mode ? 35U : 90U;
 int32_t diff[4],cps[4];
 g_wheels.seq=s->rx_frames;
 g_wheels.rx_errors=s->rx_errors;g_wheels.rx_overflows=s->rx_overflows;
 g_wheels.age_ms=s->rx_frames?now-stamp:0xffffffffU;
 for(i=0;i<4;i++)g_wheels.total[i]=s->enc_total[i];
 if(g_wheels.fault) return;
 if(!s->enc_online || g_wheels.age_ms>WHEEL_FEEDBACK_FRESH_MS || e!=errs ||
    (seeded && now-stamp0>WHEEL_FEEDBACK_FRESH_MS)){
   if(e!=errs)g_wheels.reason=WF_RX_ERROR;
   else if(!s->rx_frames)g_wheels.reason=WF_NO_FRAME;
   else g_wheels.reason=WF_STALE;
   errs=e;seq=s->rx_frames;seeded=0;g_wheels.valid=0;g_wheels.quiet=0;
   if(g_wheels.started) WheelFeedback_Trip(1U,0U);
   return;
 }
 if(seq==s->rx_frames)return;
 seq=s->rx_frames;dt=stamp-stamp0;
 if(!seeded){for(i=0;i<4;i++)prev[i]=(uint32_t)s->enc_total[i];stamp0=stamp;seeded=1;g_wheels.reason=WF_QUALIFY;return;}
 if(dt<WHEEL_FEEDBACK_MIN_WINDOW_MS)return;
 if(dt>g_wheels.max_gap_ms)g_wheels.max_gap_ms=dt;
 for(i=0;i<4;i++){
   diff[i]=(int32_t)((uint32_t)s->enc_total[i]-prev[i]);
   if(mag32(diff[i])>dt*7U+40U){g_wheels.reason=WF_JUMP;seeded=0;g_wheels.valid=0;g_wheels.quiet=0;
     if(g_wheels.started)WheelFeedback_Trip(3U,i+1U);return;}
   cps[i]=-diff[i]*1000/(int32_t)dt; /* raw counters on verified V9 vehicle decrease forwards */
 }
 for(i=0;i<4;i++){
   uint32_t motor_mag=mag32(g_wheels.out_pwm[i]);
   prev[i]=(uint32_t)s->enc_total[i];g_wheels.delta[i]=diff[i];g_wheels.cps[i]=cps[i];
   /* A long window must not hide slow creep; require both <=2 ticks and the original cps gate. */
   if(mag32(cps[i])>WHEEL_FEEDBACK_QUIET_CPS || mag32(diff[i])>WHEEL_FEEDBACK_QUIET_TICKS)moving=1;
   if(motor_mag || moving)quiet=0;
   if(g_wheels.started && motor_mag>=250U && mag32(cps[i])>=90U)
       g_wheels.motion_mask|=1U<<i;
   /* Monitor missing motion only; do not tune, clamp, or close the native PWM loop. */
   if(g_wheels.started && motor_mag>=250U && now-driven_ms[i]>=250U && mag32(cps[i])<min_cps){
     if(g_wheels.bad_ms[i]<stall_limit)g_wheels.bad_ms[i]+=dt;
     if(g_wheels.bad_ms[i]>=stall_limit){WheelFeedback_Trip(2U,i+1U);return;}
   }else g_wheels.bad_ms[i]=0;
 }
 stamp0=stamp;g_wheels.dt_ms=dt;g_wheels.moving=moving;g_wheels.valid=1;
 g_wheels.quiet=quiet?(g_wheels.quiet<WHEEL_FEEDBACK_QUIET_NEED?g_wheels.quiet+1U:WHEEL_FEEDBACK_QUIET_NEED):0U;
 g_wheels.reason=moving?WF_MOVING:(g_wheels.quiet>=WHEEL_FEEDBACK_QUIET_NEED?WF_OK:WF_QUALIFY);
}
