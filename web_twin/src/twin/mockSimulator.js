/* 与 ESP32/src/mcd_twin.h 完全一致的通道① 8085mm 几何参数 */
const R = 300;
const ARC90 = (Math.PI / 2) * R;
const L_START_CP1 = 500;
const L_CP1_T1 = 250;
const L_T1_CP2 = 540;
const L_CP2_T2 = 260;
const L_T2_CP3 = 250;
const L_CENTER = 2600;
const L_CP35_T3 = 250;
const L_T3_CP4 = 260;
const L_CP4_T4 = 540;
const L_T4_PARK = 750;

const S_CP1 = L_START_CP1;
const S_T1_IN = S_CP1 + L_CP1_T1;
const S_T1_OUT = S_T1_IN + ARC90;
const S_CP2 = S_T1_OUT + L_T1_CP2;
const S_T2_IN = S_CP2 + L_CP2_T2;
const S_T2_OUT = S_T2_IN + ARC90;
const S_CP3 = S_T2_OUT + L_T2_CP3;
const S_CP35 = S_CP3 + L_CENTER;
const S_T3_IN = S_CP35 + L_CP35_T3;
const S_T3_OUT = S_T3_IN + ARC90;
const S_CP4 = S_T3_OUT + L_T3_CP4;
const S_T4_IN = S_CP4 + L_CP4_T4;
const S_T4_OUT = S_T4_IN + ARC90;
const S_PARK = S_T4_OUT + L_T4_PARK;

const S_GATE_STOP = S_CP3 + 980; /* 通道①闸杆前停等弧长 */

function evalTrackPose(carMode, s) {
  const yTop = R + L_T1_CP2 + L_CP2_T2 + R; /* 1400 */
  const xT1 = L_START_CP1 + L_CP1_T1;       /* 750 */
  const xV1 = xT1 + R;                      /* 1050 */
  const xT2c = xV1 + R;                     /* 1350 */
  const xCp3 = xT2c + L_T2_CP3;             /* 1600 */
  const xCp35 = xCp3 + L_CENTER;            /* 4200 */
  const xT3c = xCp35 + L_CP35_T3;           /* 4450 */
  const xV2 = xT3c + R;                     /* 4750 */
  const xT4c = xV2 + R;                     /* 5050 */

  let lx = 0, ly = yTop, lth = 0;
  if (s <= S_T1_IN) {
    lx = s; ly = yTop; lth = 0;
  } else if (s <= S_T1_OUT) {
    const a = (s - S_T1_IN) / R;
    lx = xT1 + R * Math.sin(a);
    ly = (yTop - R) + R * Math.cos(a);
    lth = -a * (180 / Math.PI);
  } else if (s <= S_T2_IN) {
    lx = xV1;
    ly = (yTop - R) - (s - S_T1_OUT);
    lth = -90;
  } else if (s <= S_T2_OUT) {
    const a = (s - S_T2_IN) / R;
    lx = xT2c - R * Math.cos(a);
    ly = R - R * Math.sin(a);
    lth = -90 + a * (180 / Math.PI);
  } else if (s <= S_T3_IN) {
    lx = xT2c + (s - S_T2_OUT);
    ly = 0;
    lth = 0;
  } else if (s <= S_T3_OUT) {
    const a = (s - S_T3_IN) / R;
    lx = xT3c + R * Math.sin(a);
    ly = R - R * Math.cos(a);
    lth = a * (180 / Math.PI);
  } else if (s <= S_T4_IN) {
    lx = xV2;
    ly = R + (s - S_T3_OUT);
    lth = 90;
  } else if (s <= S_T4_OUT) {
    const a = (s - S_T4_IN) / R;
    lx = xT4c - R * Math.cos(a);
    ly = (yTop - R) + R * Math.sin(a);
    lth = 90 - a * (180 / Math.PI);
  } else {
    lx = xT4c + (s - S_T4_OUT);
    ly = yTop;
    lth = 0;
  }

  if (carMode === 2) {
    ly = -ly;
    lth = -lth;
  }
  return { x: Math.round(lx), y: Math.round(ly), th: Math.round(lth) };
}

function approach(cur, tgt, maxStep) {
  const d = tgt - cur;
  if (d > maxStep) return cur + maxStep;
  if (d < -maxStep) return cur - maxStep;
  return tgt;
}

export class MockSimulator {
  constructor() {
    this.carMode = 1;
    this.targetColor = 1;
    this.speedScale = 1;
    this.gateMode = 'auto'; /* 'auto' | 'open' | 'closed' */
    this.restart();
  }

  restart() {
    this.s = 0;
    this.state = 1;
    this.stageT = 0;
    this.subStep = 0;
    this.gateDone = false;
    this.gateClosed = false;
    this.alignMm = 0;
    this.alignGoalMm = 0;
    this.baseDeg = 0;
    this.bigDeg = 90;
    this.smallDeg = 0;
    this.grip = 0;
    this.cp2Phase = 0;
    this.cp2Slot = 0;
    this.cp2Cx = 0;
    this.cp2YawX10 = 0;
  }

  setCarMode(mode) {
    this.carMode = mode === 2 ? 2 : 1;
    this.restart();
  }

  setTargetColor(c) {
    this.targetColor = c;
    this.restart();
  }

  setSpeedScale(spd) {
    this.speedScale = spd;
  }

  cycleGateMode() {
    if (this.gateMode === 'auto') this.gateMode = 'closed';
    else if (this.gateMode === 'closed') this.gateMode = 'open';
    else this.gateMode = 'auto';
    return this.gateMode;
  }

  step(rawDt) {
    const dt = Math.min(0.05, rawDt) * this.speedScale;
    this.stageT += dt;

    /* 底座转角：+90°=逆时针(车左侧), -90°=顺时针(车右侧)
     * - CP1 扫码立架：小车1在左侧(+90°)，小车2在右侧(-90°)
     * - CP2 取料台(-X侧)：小车1朝-Y故在右侧(-90°)，小车2朝+Y故在左侧(+90°)
     * - CP4 放料台(+X外侧)：小车1朝+Y故在右侧(-90°)，小车2朝-Y故在左侧(+90°)
     */
    const scanBase = this.carMode === 1 ? 90 : -90;
    const pickBase = this.carMode === 1 ? -90 : 90;
    const dropBase = this.carMode === 1 ? -90 : 90;

    const cruiseV = 580; /* mm/s */
    const turnV = 440;
    const apprV = 340;
    const baseSlew = 75;
    const armSlew = 55;

    let tgtBase = this.baseDeg;
    let tgtBig = this.bigDeg;
    let tgtSmall = this.smallDeg;
    let vl53Mm = 1800;
    let gatePaused = 0;

    switch (this.state) {
      case 1: /* WAIT_START */
        if (this.stageT >= 0.8) this.go(2);
        break;
      case 2: /* LEAVE_BOX */
        this.s += 550 * dt;
        if (this.s >= 180) this.go(3);
        break;
      case 3: /* TO_CP1 */
        this.s += apprV * dt;
        if (this.s >= S_CP1) { this.s = S_CP1; this.go(4); }
        break;
      case 4: /* BRAKE_CP1 */
        if (this.stageT >= 0.35) this.go(5);
        break;
      case 5: /* CP1_TURN */
        tgtBase = scanBase;
        if (Math.abs(this.baseDeg - tgtBase) < 1) this.go(6);
        break;
      case 6: /* CP1_SCAN */
        if (this.stageT >= 1.2) this.go(7);
        break;
      case 7: /* CP1_HOME */
        tgtBase = 0;
        if (Math.abs(this.baseDeg) < 1) this.go(8);
        break;
      case 8: /* DEPART_CP1 */
        this.s += cruiseV * dt;
        if (this.s >= S_CP1 + 160) this.go(9);
        break;
      case 9: /* CP1_TO_TURN90 */
        this.s += turnV * dt;
        if (this.s >= S_T1_OUT + 120) this.go(10);
        break;
      case 10: /* TO_CP2 */
        this.s += apprV * dt;
        if (this.s >= S_CP2) { this.s = S_CP2; this.go(11); }
        break;
      case 11: /* BRAKE_CP2 */
        if (this.stageT >= 0.35) this.go(12);
        break;
      case 12: /* CP2_TURN */
        tgtBase = pickBase;
        if (Math.abs(this.baseDeg - tgtBase) < 1) {
          /* 红=S1(-110mm), 绿=S2(0mm), 蓝=S3(+110mm)，小车1/2均与料台槽位严格对齐 */
          this.cp2Slot = this.targetColor;
          this.alignGoalMm = this.targetColor === 1 ? -110 : (this.targetColor === 3 ? 110 : 0);
          this.alignMm = 0;
          this.cp2Phase = 1;
          this.cp2YawX10 = 0;
          this.go(13);
        }
        break;
      case 13: /* CP2_ALIGN */ {
        const goalCx = this.carMode === 1 ? 360 : 335;
        if (this.stageT < 0.45) {
          this.cp2Phase = 1; /* 定工位 */
          this.cp2Cx = goalCx - Math.round((this.alignGoalMm - this.alignMm) * 1.22);
        } else if (this.stageT < 0.75) {
          this.cp2Phase = 2; /* 停稳观测 */
          this.cp2Cx = goalCx - Math.round((this.alignGoalMm - this.alignMm) * 1.22);
        } else {
          this.cp2Phase = 3; /* 有界点动 */
          this.alignMm = approach(this.alignMm, this.alignGoalMm, 190 * dt);
          this.s = S_CP2 + this.alignMm;
          const remMm = this.alignGoalMm - this.alignMm;
          this.cp2Cx = goalCx - Math.round(remMm * 1.22);
          this.cp2YawX10 = Math.max(-15, Math.min(15, Math.round(remMm * 0.4)));
          if (Math.abs(remMm) < 1 && this.stageT >= 1.35) {
            this.cp2Phase = 4; /* 已锁定 */
            this.cp2Cx = goalCx;
            this.cp2YawX10 = 0;
            this.subStep = 0;
            this.go(14);
          }
        }
        break;
      }
      case 14: /* CP2_GRASP */
        if (this.subStep === 0) {
          this.grip = 0; tgtBig = 54; tgtSmall = 14;
          if (Math.abs(this.bigDeg - tgtBig) < 1.5 && Math.abs(this.smallDeg - tgtSmall) < 1.5) {
            this.subStep = 1; this.stageT = 0;
          }
        } else if (this.subStep === 1) {
          tgtBig = 41; tgtSmall = 27;
          if (Math.abs(this.bigDeg - tgtBig) < 1.5 && Math.abs(this.smallDeg - tgtSmall) < 1.5) {
            this.subStep = 2; this.stageT = 0;
          }
        } else if (this.subStep === 2) {
          this.grip = 1;
          if (this.stageT >= 0.35) { this.subStep = 3; this.stageT = 0; }
        } else if (this.subStep === 3) {
          tgtBig = 65; tgtSmall = 6;
          if (Math.abs(this.bigDeg - tgtBig) < 1.5) { this.subStep = 4; this.stageT = 0; }
        } else if (this.subStep === 4) {
          tgtBig = 90; tgtSmall = 0;
          if (Math.abs(this.bigDeg - 90) < 1.5) { this.subStep = 5; this.stageT = 0; }
        } else {
          tgtBase = 0;
          if (Math.abs(this.baseDeg) < 1.5) this.go(15);
        }
        break;
      case 15: /* DEPART_CP2 */
        this.cp2Phase = 0;
        this.cp2Slot = 0;
        this.cp2Cx = 0;
        this.cp2YawX10 = 0;
        this.s += cruiseV * dt;
        if (this.s >= S_CP2 + 180) this.go(16);
        break;
      case 16: /* CP2_TO_CP3 */
        this.s += turnV * dt;
        if (this.s >= S_CP3) { this.s = S_CP3; this.go(17); }
        break;
      case 17: /* BRAKE_CP3 */
        if (this.stageT >= 0.25) this.go(18);
        break;
      case 18: /* DEPART_CP3 */
        this.s += cruiseV * dt;
        if (this.s >= S_CP3 + 160) this.go(19);
        break;
      case 19: /* CENTER_STRAIGHT */ {
        const distToGate = S_GATE_STOP + 240 - this.s;
        const shouldClose =
          this.gateMode === 'closed' ||
          (this.gateMode === 'auto' && !this.gateDone && this.s >= S_GATE_STOP - 180);
        this.gateClosed = shouldClose;

        if (shouldClose && distToGate > 0 && distToGate < 520) {
          vl53Mm = Math.max(220, Math.round(distToGate));
        }

        if (shouldClose && this.s >= S_GATE_STOP) {
          gatePaused = 1;
          vl53Mm = 260;
          if (this.gateMode === 'auto' && this.stageT >= 2.2) {
            this.gateDone = true;
            this.gateClosed = false;
          }
        } else {
          if (!shouldClose) this.stageT = 0;
          this.s += cruiseV * dt;
          if (this.s >= S_CP35) { this.s = S_CP35; this.go(20); }
        }
        break;
      }
      case 20: /* BRAKE_CP35 */
        this.gateClosed = this.gateMode === 'closed';
        if (this.stageT >= 0.25) this.go(21);
        break;
      case 21: /* EXIT_TURN */
        this.s += turnV * dt;
        if (this.s >= S_T3_OUT + 80) this.go(22);
        break;
      case 22: /* TO_CP4 */
        this.s += apprV * dt;
        if (this.s >= S_CP4) { this.s = S_CP4; this.go(23); }
        break;
      case 23: /* BRAKE_CP4 */
        if (this.stageT >= 0.35) { this.subStep = 0; this.go(24); }
        break;
      case 24: /* CP4_DROP: 先悬停台面上方，再下探对准台面中心松爪 */
        if (this.subStep === 0) {
          tgtBase = dropBase;
          if (Math.abs(this.baseDeg - tgtBase) < 1.5) { this.subStep = 1; this.stageT = 0; }
        } else if (this.subStep === 1) {
          tgtBig = 54; tgtSmall = 14;
          if (Math.abs(this.bigDeg - tgtBig) < 1.5 && Math.abs(this.smallDeg - tgtSmall) < 1.5) {
            this.subStep = 2; this.stageT = 0;
          }
        } else if (this.subStep === 2) {
          tgtBig = 41; tgtSmall = 27;
          if (Math.abs(this.bigDeg - tgtBig) < 1.5 && Math.abs(this.smallDeg - tgtSmall) < 1.5 && this.stageT >= 0.20) {
            this.subStep = 3; this.stageT = 0;
          }
        } else if (this.subStep === 3) {
          this.grip = 0;
          if (this.stageT >= 0.35) { this.subStep = 4; this.stageT = 0; }
        } else if (this.subStep === 4) {
          tgtBig = 65; tgtSmall = 6;
          if (Math.abs(this.bigDeg - tgtBig) < 1.5) { this.subStep = 5; this.stageT = 0; }
        } else if (this.subStep === 5) {
          tgtBig = 90; tgtSmall = 0;
          if (Math.abs(this.bigDeg - 90) < 1.5) { this.subStep = 6; this.stageT = 0; }
        } else {
          tgtBase = 0;
          if (Math.abs(this.baseDeg) < 1.5) this.go(25);
        }
        break;
      case 25: /* DEPART_CP4 */
        this.s += cruiseV * dt;
        if (this.s >= S_CP4 + 160) this.go(26);
        break;
      case 26: /* TO_PARK */
        this.s += turnV * dt;
        if (this.s >= S_PARK) { this.s = S_PARK; this.go(27); }
        break;
      case 27: /* BRAKE_PARK */
        if (this.stageT >= 0.35) this.go(28);
        break;
      case 28: /* DONE */
      default:
        if (this.stageT >= 2.8) this.restart();
        break;
    }

    this.baseDeg = approach(this.baseDeg, tgtBase, baseSlew * dt);
    this.bigDeg = approach(this.bigDeg, tgtBig, armSlew * dt);
    this.smallDeg = approach(this.smallDeg, tgtSmall, armSlew * dt);

    const pose = evalTrackPose(this.carMode, this.s);
    const goalCx = this.carMode === 1 ? 360 : 335;

    return {
      online: true,
      car_mode: this.carMode,
      state: this.state,
      can_switch: this.state <= 1 ? 1 : 0,
      target_color: this.targetColor,
      gate_paused: gatePaused,
      line_online: 1,
      enc_online: 1,
      align_mm: Math.round(this.alignMm),
      align_dx: this.cp2Cx || goalCx,
      age_ms: 0,
      mode_selected: 1,
      start_armed: this.state >= 2 ? 1 : 0,
      rx_cmds: 0,
      vl53_online: 1,
      vl53_mm: vl53Mm,
      cp2_phase: this.cp2Phase,
      cp2_note: 0,
      cp2_slot: this.cp2Slot,
      cp2_anchor: this.targetColor,
      cp2_goal_cx: goalCx,
      cp2_yaw_x10: this.cp2YawX10,
      mcd_x: pose.x,
      mcd_y: pose.y,
      mcd_th: pose.th,
      mcd_b: Math.round(this.baseDeg),
      mcd_l: Math.round(this.bigDeg),
      mcd_s: Math.round(this.smallDeg),
      mcd_g: this.grip,
      _mockGateClosed: this.gateClosed,
    };
  }

  go(nextState) {
    this.state = nextState;
    this.stageT = 0;
  }
}
