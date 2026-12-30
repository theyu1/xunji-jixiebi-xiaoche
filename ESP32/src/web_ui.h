#pragma once
#include <pgmspace.h>

static const char WEB_UI_HTML[] PROGMEM = R"rawliteral(<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<title>AGV 无线控制端</title>
<style>
  :root {
    --bg: #f4f7fb;
    --card: #ffffff;
    --border: #e2e8f0;
    --text: #0f172a;
    --muted: #64748b;
    --blue: #1d4ed8;
    --blue-dark: #1e3a8a;
    --blue-soft: #eff6ff;
    --green: #059669;
    --green-dark: #065f46;
    --green-soft: #ecfdf5;
    --red: #dc2626;
    --red-dark: #b91c1c;
    --red-soft: #fef2f2;
    --amber: #d97706;
    --amber-soft: #fffbeb;
  }
  * { box-sizing: border-box; -webkit-tap-highlight-color: transparent; }
  body {
    margin: 0;
    padding: 14px 14px 28px;
    font-family: -apple-system, BlinkMacSystemFont, "PingFang SC", "Microsoft YaHei", "Helvetica Neue", Arial, sans-serif;
    background: var(--bg);
    color: var(--text);
  }
  .wrap { max-width: 480px; margin: 0 auto; }

  .card {
    background: var(--card);
    border: 1px solid var(--border);
    border-radius: 16px;
    padding: 16px;
    margin-bottom: 14px;
    box-shadow: 0 2px 10px rgba(15, 23, 42, 0.04);
  }

  /* 顶部状态栏 */
  .top-row {
    display: flex;
    align-items: center;
    justify-content: space-between;
    gap: 10px;
    margin-bottom: 12px;
  }
  .title { font-size: 16px; font-weight: 700; color: var(--blue-dark); }
  .pill {
    display: inline-flex;
    align-items: center;
    gap: 6px;
    padding: 5px 11px;
    border-radius: 999px;
    font-size: 12px;
    font-weight: 700;
  }
  .pill .dot {
    width: 8px; height: 8px; border-radius: 50%; display: inline-block;
  }
  .pill-on  { background: var(--green-soft); color: var(--green-dark); }
  .pill-on .dot { background: var(--green); }
  .pill-off { background: var(--amber-soft); color: #92400e; }
  .pill-off .dot { background: var(--amber); }
  .pill-gray { background: #f1f5f9; color: #475569; }
  .pill-gray .dot { background: #94a3b8; }

  .mcd-row {
    display: flex;
    gap: 8px;
    margin-top: 10px;
  }
  .mcd-input {
    flex: 1;
    min-width: 0;
    height: 40px;
    padding: 0 10px;
    border: 1px solid var(--border);
    border-radius: 10px;
    font-size: 14px;
    font-weight: 600;
    color: var(--text);
    background: #fff;
  }
  .mcd-port { width: 88px; flex: 0 0 88px; }
  .mcd-btn {
    height: 40px;
    padding: 0 12px;
    border: none;
    border-radius: 10px;
    font-size: 13px;
    font-weight: 700;
    cursor: pointer;
    color: #fff;
    background: var(--blue);
    flex: 1;
  }
  .mcd-btn.sec { background: #64748b; }
  .mcd-btn.on  { background: var(--green); }

  .hero {
    display: flex;
    align-items: center;
    justify-content: space-between;
    gap: 12px;
    padding: 14px;
    border-radius: 14px;
    background: #f8fafc;
    border: 1px solid var(--border);
  }
  .car-badge {
    display: inline-flex;
    align-items: center;
    justify-content: center;
    min-width: 96px;
    padding: 10px 14px;
    border-radius: 12px;
    font-size: 20px;
    font-weight: 800;
    color: #fff;
    background: #94a3b8;
    letter-spacing: 0.5px;
    flex-shrink: 0;
  }
  .car-badge.c1 { background: linear-gradient(135deg, #2563eb, #1e3a8a); }
  .car-badge.c2 { background: linear-gradient(135deg, #10b981, #047857); }
  .car-badge.pending {
    background: linear-gradient(135deg, #0ea5e9, #0284c7);
    font-size: 14px;
    padding: 10px 10px;
  }
  .car-badge.estop { background: linear-gradient(135deg, #ef4444, #991b1b); }

  .state-box { flex: 1; min-width: 0; }
  .state-label { font-size: 12px; color: var(--muted); margin-bottom: 3px; }
  .state-name {
    font-size: 18px;
    font-weight: 800;
    color: var(--text);
    line-height: 1.25;
    word-break: break-word;
  }
  .state-name.estop { color: var(--red); }

  /* 模式切换区 */
  .sec-title {
    font-size: 13px;
    font-weight: 700;
    color: var(--muted);
    margin: 0 0 12px;
    letter-spacing: 0.3px;
  }
  .mode-grid {
    display: grid;
    grid-template-columns: 1fr 1fr;
    gap: 12px;
  }
  .mode-btn {
    appearance: none;
    border: 2px solid var(--border);
    border-radius: 14px;
    background: #ffffff;
    padding: 16px 10px;
    min-height: 82px;
    cursor: pointer;
    text-align: center;
    transition: transform 0.08s ease, border-color 0.15s ease, background 0.15s ease;
    color: var(--text);
  }
  .mode-btn:active:not(:disabled) { transform: scale(0.97); }
  .mode-btn .m-main { display: block; font-size: 18px; font-weight: 800; margin-bottom: 4px; }
  .mode-btn .m-sub  { display: block; font-size: 12px; color: var(--muted); font-weight: 600; }

  .mode-btn.active-c1 {
    border-color: var(--blue);
    background: var(--blue-soft);
    color: var(--blue-dark);
    box-shadow: 0 0 0 2px rgba(37, 99, 235, 0.16);
  }
  .mode-btn.active-c1 .m-sub { color: var(--blue); }

  .mode-btn.active-c2 {
    border-color: var(--green);
    background: var(--green-soft);
    color: var(--green-dark);
    box-shadow: 0 0 0 2px rgba(5, 150, 105, 0.16);
  }
  .mode-btn.active-c2 .m-sub { color: var(--green); }

  .mode-btn:disabled {
    opacity: 0.52;
    cursor: not-allowed;
  }

  .guide-tip {
    margin-top: 10px;
    padding: 10px 12px;
    border-radius: 10px;
    font-size: 13px;
    font-weight: 700;
    background: var(--blue-soft);
    color: var(--blue-dark);
    display: none;
  }
  .guide-tip.show { display: block; }
  .guide-tip.warn { background: var(--amber-soft); color: #92400e; }
  .guide-tip.ok   { background: var(--green-soft); color: var(--green-dark); }

  .start-btn {
    width: 100%;
    margin-top: 12px;
    min-height: 58px;
    border: none;
    border-radius: 14px;
    background: linear-gradient(135deg, #10b981, #059669);
    color: #ffffff;
    font-size: 18px;
    font-weight: 800;
    letter-spacing: 0.6px;
    cursor: pointer;
    box-shadow: 0 5px 14px rgba(5, 150, 105, 0.28);
    transition: transform 0.08s ease, opacity 0.15s ease;
  }
  .start-btn:active:not(:disabled) { transform: scale(0.98); }
  .start-btn:disabled {
    background: #cbd5e1;
    color: #64748b;
    box-shadow: none;
    cursor: not-allowed;
  }

  /* 实时遥测卡片 */
  .tele-grid {
    display: grid;
    grid-template-columns: 1fr 1fr;
    gap: 10px;
  }
  .tele-item {
    background: #f8fafc;
    border: 1px solid var(--border);
    border-radius: 12px;
    padding: 11px 12px;
  }
  .tele-item.wide { grid-column: span 2; }
  .t-k { font-size: 12px; color: var(--muted); margin-bottom: 4px; }
  .t-v { font-size: 16px; font-weight: 800; color: var(--text); display: flex; align-items: center; gap: 6px; }
  .c-dot { width: 11px; height: 11px; border-radius: 50%; display: inline-block; flex-shrink: 0; }
  .ok-txt   { color: var(--green-dark); }
  .warn-txt { color: var(--amber); }
  .err-txt  { color: var(--red); }

  /* 底部操作区：复位重启与紧急急停分列，留足间距防误触 */
  .reset-wrap { margin-top: 22px; }
  .reset-btn {
    width: 100%;
    min-height: 54px;
    border: none;
    border-radius: 14px;
    background: linear-gradient(135deg, #f59e0b, #d97706);
    color: #ffffff;
    font-size: 17px;
    font-weight: 800;
    letter-spacing: 0.6px;
    cursor: pointer;
    box-shadow: 0 5px 14px rgba(217, 119, 6, 0.26);
    transition: transform 0.08s ease, opacity 0.15s ease;
  }
  .reset-btn:active:not(:disabled) { transform: scale(0.98); }
  .reset-btn:disabled {
    background: #cbd5e1;
    color: #64748b;
    box-shadow: none;
    cursor: not-allowed;
  }
  .reset-btn.arming {
    background: linear-gradient(135deg, #ea580c, #c2410c);
    box-shadow: 0 5px 16px rgba(234, 88, 12, 0.36);
  }
  .estop-wrap { margin-top: 24px; }
  .estop-btn {
    width: 100%;
    min-height: 66px;
    border: none;
    border-radius: 16px;
    background: linear-gradient(135deg, #ef4444, #b91c1c);
    color: #ffffff;
    font-size: 20px;
    font-weight: 900;
    letter-spacing: 1px;
    cursor: pointer;
    box-shadow: 0 6px 18px rgba(220, 38, 38, 0.32);
    transition: transform 0.08s ease, filter 0.12s ease;
  }
  .estop-btn:active { transform: scale(0.98); filter: brightness(0.92); }
  .estop-hint {
    text-align: center;
    font-size: 12px;
    color: var(--muted);
    margin-top: 8px;
  }

  .toast {
    position: fixed;
    left: 50%;
    bottom: 18px;
    transform: translateX(-50%);
    background: rgba(15, 23, 42, 0.9);
    color: #fff;
    padding: 9px 16px;
    border-radius: 999px;
    font-size: 13px;
    font-weight: 600;
    opacity: 0;
    pointer-events: none;
    transition: opacity 0.2s ease;
    z-index: 99;
    white-space: nowrap;
  }
  .toast.show { opacity: 1; }
</style>
</head>
<body>
<div class="wrap">
  <div class="card">
    <div class="top-row">
      <div class="title">AGV 无线控制端</div>
      <div id="linkPill" class="pill pill-off"><span class="dot"></span><span id="linkText">STM32 离线</span></div>
    </div>
    <div class="hero">
      <div id="carBadge" class="car-badge">--</div>
      <div class="state-box">
        <div class="state-label">当前状态机 <span id="stateCode"></span></div>
        <div id="stateName" class="state-name">等待 STM32 响应...</div>
      </div>
    </div>
  </div>

  <div class="card">
    <div class="sec-title">车辆模式切换（通道①）</div>
    <div class="mode-grid">
      <button id="btnCar1" class="mode-btn" type="button" onclick="setCarMode(1)" disabled>
        <span class="m-main">小车 1</span>
        <span class="m-sub">上方产线</span>
      </button>
      <button id="btnCar2" class="mode-btn" type="button" onclick="setCarMode(2)" disabled>
        <span class="m-main">小车 2</span>
        <span class="m-sub">下方产线</span>
      </button>
    </div>
    <div id="guideTip" class="guide-tip warn show">仅发车前等待态可切换，发车后已自动锁定</div>
    <button id="btnStart" class="start-btn" type="button" onclick="triggerStart()" disabled>确认发车 (START)</button>
  </div>

  <div class="card">
    <div class="sec-title">实时遥测</div>
    <div class="tele-grid">
      <div class="tele-item">
        <div class="t-k">目标颜色</div>
        <div id="valColor" class="t-v">--</div>
      </div>
      <div class="tele-item">
        <div class="t-k">闸杆避障</div>
        <div id="valGate" class="t-v">--</div>
      </div>
      <div class="tele-item">
        <div class="t-k">8路循迹</div>
        <div id="valLine" class="t-v">--</div>
      </div>
      <div class="tele-item">
        <div class="t-k">底盘编码器</div>
        <div id="valEnc" class="t-v">--</div>
      </div>
      <div class="tele-item">
        <div class="t-k">控制指令回执</div>
        <div id="valRxCmds" class="t-v">--</div>
      </div>
      <div class="tele-item">
        <div class="t-k">CP2 识别工位 / 锚点</div>
        <div id="valSlot" class="t-v">--</div>
      </div>
      <div class="tele-item wide">
        <div class="t-k">CP2 闭环对正（位移 / 锚点cx / 偏航补偿）</div>
        <div id="valAlign" class="t-v">0 mm | cx 0 / 0 px | 0.0°</div>
      </div>
    </div>
  </div>

  <div class="card">
    <div class="top-row" style="margin-bottom:10px">
      <div class="sec-title" style="margin:0">NX MCD 数字孪生 (TCP Server)</div>
      <div id="mcdPill" class="pill pill-gray"><span class="dot"></span><span id="mcdState">已关闭</span></div>
    </div>
    <div class="tele-grid">
      <div class="tele-item wide">
        <div class="t-k">底盘位姿 X / Y / θ (mm / deg)</div>
        <div id="valMcdPose" class="t-v">X 0 | Y 0 | θ 0°</div>
      </div>
      <div class="tele-item wide">
        <div class="t-k">机械臂 Base / Big / Small / Grip</div>
        <div id="valMcdArm" class="t-v">B 0° | L 90° | S 0° | G 0</div>
      </div>
    </div>
    <div class="mcd-row">
      <input id="mcdIp" class="mcd-input" type="text" value="192.168.4.1" readonly title="ESP32 TCP 服务端地址（在 NX MCD 中填此 IP）">
      <input id="mcdPort" class="mcd-input mcd-port" type="number" min="1" max="65535" placeholder="5000">
    </div>
    <div class="mcd-row">
      <button class="mcd-btn" type="button" onclick="saveMcdCfg()">应用监听端口</button>
      <button id="btnMcdToggle" class="mcd-btn sec" type="button" onclick="toggleMcd()">停止服务</button>
    </div>
  </div>

  <div class="reset-wrap">
    <button id="btnReset" class="reset-btn" type="button" onclick="triggerReset()" disabled>复位重启 (RESET)</button>
  </div>

  <div class="estop-wrap">
    <button id="btnEstop" class="estop-btn" type="button" onclick="triggerEstop()">紧急急停 (ESTOP)</button>
    <div class="estop-hint">急停后可点上方「复位重启」软重启主控，无需断电</div>
  </div>
</div>

<div id="toast" class="toast"></div>

<script>
const STATE_MAP = {
  0: "开机初始化",
  1: "等待压起点黑框",
  2: "脱离起点框",
  3: "驶向CP1",
  4: "CP1刹车",
  5: "CP1转臂扫码",
  6: "CP1扫码中",
  7: "CP1底座回正",
  8: "离开CP1",
  9: "CP1过90°弯",
  10: "驶向CP2",
  11: "CP2刹车",
  12: "CP2转臂取料",
  13: "CP2视觉对正",
  14: "CP2抓取中",
  15: "离开CP2",
  16: "CP2驶向CP3",
  17: "CP3刹车",
  18: "离开CP3",
  19: "通道1中间直道",
  20: "CP3.5刹车",
  21: "CP3.5切锁线",
  22: "驶向CP4放料",
  23: "CP4刹车",
  24: "CP4放料中",
  25: "离开CP4",
  26: "驶向终点停车位",
  27: "终点刹车",
  28: "任务完成",
  99: "紧急急停"
};

const COLOR_MAP = {
  1: { name: "红色 (1)", shortName: "红", hex: "#dc2626" },
  2: { name: "绿色 (2)", shortName: "绿", hex: "#059669" },
  3: { name: "蓝色 (3)", shortName: "蓝", hex: "#2563eb" }
};

const SLOT_MAP = {
  1: "S1(左)",
  2: "S2(中)",
  3: "S3(右)"
};

const CP2_PHASE_MAP = {
  1: "定工位",
  2: "停稳采样",
  3: "有界点动",
  4: "已锁定"
};

const CP2_NOTE_MAP = {
  0: "",
  1: "定位超时兜底",
  2: "视觉短丢兜底",
  3: "对正超时兜底",
  4: "限距兜底",
  5: "停滞兜底"
};

let polling = false;
let toastTimer = null;
let resetNoticeUntil = 0;
let resetConfirmUntil = 0;
let resetConfirmTimer = null;
let mcdEnabled = true;

function showToast(msg) {
  const el = document.getElementById("toast");
  el.textContent = msg;
  el.classList.add("show");
  if (toastTimer) clearTimeout(toastTimer);
  toastTimer = setTimeout(() => el.classList.remove("show"), 1600);
}

function renderStatus(d) {
  const online = !!d.online;
  const linkPill = document.getElementById("linkPill");
  const linkText = document.getElementById("linkText");
  linkPill.className = "pill " + (online ? "pill-on" : "pill-off");
  linkText.textContent = online ? ("STM32 在线 (" + d.age_ms + "ms)") : "STM32 离线";

  const carBadge = document.getElementById("carBadge");
  const stateCode = document.getElementById("stateCode");
  const stateName = document.getElementById("stateName");

  const modeSelected = !!d.mode_selected;
  const startArmed = !!d.start_armed;
  const waitSelect = online && (d.state === 1) && !modeSelected;

  if (!online) {
    carBadge.className = "car-badge";
    carBadge.textContent = "离线";
    stateCode.textContent = "";
    stateName.className = "state-name";
    stateName.textContent = "未收到 STM32 状态帧";
  } else {
    const isEstop = (d.state === 99);
    if (isEstop) {
      carBadge.className = "car-badge estop";
      carBadge.textContent = (d.car_mode === 2) ? "小车 2" : "小车 1";
    } else if (waitSelect) {
      carBadge.className = "car-badge pending";
      carBadge.textContent = "待选择模式";
    } else {
      carBadge.className = "car-badge " + (d.car_mode === 2 ? "c2" : "c1");
      carBadge.textContent = (d.car_mode === 2) ? "小车 2" : "小车 1";
    }
    stateCode.textContent = "#" + d.state;
    stateName.className = "state-name" + (isEstop ? " estop" : "");
    stateName.textContent = STATE_MAP[d.state] || ("未知状态 (" + d.state + ")");
  }

  const btn1 = document.getElementById("btnCar1");
  const btn2 = document.getElementById("btnCar2");
  const btnStart = document.getElementById("btnStart");
  const btnReset = document.getElementById("btnReset");
  const guideTip = document.getElementById("guideTip");
  const canSwitch = online && (d.can_switch === 1);
  const canStart = online && (d.state === 1) && modeSelected && !startArmed;

  btn1.disabled = !canSwitch;
  btn2.disabled = !canSwitch;
  btn1.className = "mode-btn" + (online && !waitSelect && d.car_mode === 1 ? " active-c1" : "");
  btn2.className = "mode-btn" + (online && !waitSelect && d.car_mode === 2 ? " active-c2" : "");
  btnStart.disabled = !canStart;
  btnReset.disabled = !online;

  if (Date.now() < resetNoticeUntil) {
    guideTip.className = "guide-tip warn show";
    guideTip.textContent = "已发送复位指令，等待小车重启就绪...";
  } else if (!online || !canSwitch) {
    guideTip.className = "guide-tip warn show";
    guideTip.textContent = "仅发车前等待态可切换，发车后已自动锁定";
  } else if (d.state === 1 && !modeSelected) {
    guideTip.className = "guide-tip show";
    guideTip.textContent = "第 1 步：请选择小车 1 或小车 2";
  } else if (d.state === 1 && modeSelected && !startArmed) {
    guideTip.className = "guide-tip ok show";
    guideTip.textContent = "第 2 步：确认车头已压起点黑框，点击下方按钮发车";
  } else if (d.state === 1 && startArmed) {
    guideTip.className = "guide-tip ok show";
    guideTip.textContent = "已授权发车！等待 8 路循迹压上起点黑框...";
  } else {
    guideTip.className = "guide-tip";
  }

  const valColor = document.getElementById("valColor");
  const valGate = document.getElementById("valGate");
  const valLine = document.getElementById("valLine");
  const valEnc = document.getElementById("valEnc");
  const valRxCmds = document.getElementById("valRxCmds");
  const valSlot = document.getElementById("valSlot");
  const valAlign = document.getElementById("valAlign");

  renderMcd(d);

  if (!online) {
    valColor.textContent = "--";
    valGate.textContent = "--";
    valLine.textContent = "--";
    valEnc.textContent = "--";
    valRxCmds.textContent = "--";
    valSlot.textContent = "--";
    valAlign.textContent = "--";
    return;
  }

  const cInfo = COLOR_MAP[d.target_color];
  if (cInfo) {
    valColor.innerHTML = '<span class="c-dot" style="background:' + cInfo.hex + '"></span>' + cInfo.name;
  } else {
    valColor.textContent = "未知 (" + d.target_color + ")";
  }

  if (!d.vl53_online) {
    valGate.innerHTML = '<span class="err-txt">激光离线</span>';
  } else {
    const distTxt = (d.vl53_mm >= 8000) ? '>1.8m' : (d.vl53_mm + 'mm');
    valGate.innerHTML = d.gate_paused
      ? ('<span class="warn-txt">停等 (' + distTxt + ')</span>')
      : ('<span class="ok-txt">通行 (' + distTxt + ')</span>');
  }
  valLine.innerHTML = d.line_online ? '<span class="ok-txt">在线</span>' : '<span class="err-txt">离线</span>';
  valEnc.innerHTML  = d.enc_online  ? '<span class="ok-txt">在线</span>' : '<span class="err-txt">离线</span>';
  valRxCmds.textContent = d.rx_cmds;

  if (!d.cp2_slot && !d.cp2_phase) {
    valSlot.textContent = "待进入 CP2";
  } else {
    const sTxt = SLOT_MAP[d.cp2_slot] || "未定";
    const aInfo = COLOR_MAP[d.cp2_anchor];
    const aHtml = aInfo
      ? (' / <span class="c-dot" style="background:' + aInfo.hex + '"></span>盯' + aInfo.shortName)
      : " / 无锚点";
    const nTxt = CP2_NOTE_MAP[d.cp2_note] || "";
    const nHtml = nTxt ? (' <span class="warn-txt" style="font-size:12px">[' + nTxt + ']</span>') : "";
    valSlot.innerHTML = sTxt + aHtml + nHtml;
  }

  const yawDeg = ((d.cp2_yaw_x10 || 0) / 10).toFixed(1);
  const yawSign = (d.cp2_yaw_x10 > 0) ? "+" : "";
  const phTxt = CP2_PHASE_MAP[d.cp2_phase] || "";
  const phTail = phTxt ? (" · " + phTxt) : "";
  valAlign.textContent = d.align_mm + " mm | cx " + d.align_dx + "/" + (d.cp2_goal_cx || 0) + " | " + yawSign + yawDeg + "°" + phTail;
}

function renderMcd(d) {
  if (typeof d.mcd_enable === "undefined") return;
  mcdEnabled = !!d.mcd_enable;
  const pill = document.getElementById("mcdPill");
  const stEl = document.getElementById("mcdState");
  const btnT = document.getElementById("btnMcdToggle");
  if (!mcdEnabled) {
    pill.className = "pill pill-gray";
    stEl.textContent = "已关闭 (" + (d.mcd_tx || 0) + " 帧)";
    btnT.className = "mcd-btn on";
    btnT.textContent = "开启推送";
  } else if (d.mcd_conn) {
    pill.className = "pill pill-on";
    stEl.textContent = "已连接 (" + (d.mcd_tx || 0) + " 帧)";
    btnT.className = "mcd-btn sec";
    btnT.textContent = "暂停推送";
  } else {
    pill.className = "pill pill-off";
    stEl.textContent = "重连中 (" + (d.mcd_tx || 0) + " 帧)";
    btnT.className = "mcd-btn sec";
    btnT.textContent = "暂停推送";
  }
  document.getElementById("valMcdPose").textContent =
    "X " + (d.mcd_x || 0) + " | Y " + (d.mcd_y || 0) + " | θ " + (d.mcd_th || 0) + "°";
  document.getElementById("valMcdArm").textContent =
    "B " + (d.mcd_b || 0) + "° | L " + (d.mcd_l || 90) + "° | S " + (d.mcd_s || 0) + "° | G " + (d.mcd_g || 0);

  const ipEl = document.getElementById("mcdIp");
  const portEl = document.getElementById("mcdPort");
  if (document.activeElement !== ipEl && d.mcd_ip) {
    ipEl.value = d.mcd_ip;
  }
  if (document.activeElement !== portEl && d.mcd_port) {
    portEl.value = String(d.mcd_port);
  }
}

async function saveMcdCfg() {
  const ip = (document.getElementById("mcdIp").value || "").trim();
  const port = (document.getElementById("mcdPort").value || "").trim();
  if (!ip || !port) {
    showToast("请填写 MCD 服务端 IP 与端口");
    return;
  }
  try {
    const q = "ip=" + encodeURIComponent(ip) + "&port=" + encodeURIComponent(port) + "&enable=1";
    const res = await fetch("/api/mcd?" + q, { method: "POST" });
    if (res.ok) {
      showToast("已保存 MCD 配置并触发重连");
      setTimeout(pollStatus, 100);
    } else {
      showToast("保存失败 (" + res.status + ")");
    }
  } catch (e) {
    showToast("网络通信异常");
  }
}

async function toggleMcd() {
  const nextEn = mcdEnabled ? "0" : "1";
  try {
    const res = await fetch("/api/mcd?enable=" + nextEn, { method: "POST" });
    if (res.ok) {
      showToast(nextEn === "1" ? "已开启 MCD 推送" : "已暂停 MCD 推送");
      setTimeout(pollStatus, 100);
    } else {
      showToast("操作失败 (" + res.status + ")");
    }
  } catch (e) {
    showToast("网络通信异常");
  }
}

async function pollStatus() {
  if (polling) return;
  polling = true;
  try {
    const res = await fetch("/api/status", { cache: "no-store" });
    if (res.ok) {
      const data = await res.json();
      renderStatus(data);
    }
  } catch (e) {
    renderStatus({ online: false });
  } finally {
    polling = false;
  }
}

async function setCarMode(car) {
  try {
    const res = await fetch("/api/mode?car=" + car, { method: "POST" });
    if (res.ok) {
      showToast("已下发：切换小车 " + car);
      setTimeout(pollStatus, 80);
    } else {
      showToast("切换指令失败 (" + res.status + ")");
    }
  } catch (e) {
    showToast("网络通信异常");
  }
}

async function triggerStart() {
  try {
    const res = await fetch("/api/start", { method: "POST" });
    if (res.ok) {
      showToast("已下发：确认发车 (START)");
      setTimeout(pollStatus, 80);
    } else {
      showToast("发车指令失败 (" + res.status + ")");
    }
  } catch (e) {
    showToast("网络通信异常");
  }
}

function clearResetConfirm() {
  resetConfirmUntil = 0;
  if (resetConfirmTimer) {
    clearTimeout(resetConfirmTimer);
    resetConfirmTimer = null;
  }
  const btnReset = document.getElementById("btnReset");
  if (btnReset) {
    btnReset.classList.remove("arming");
    btnReset.textContent = "复位重启 (RESET)";
  }
}

async function triggerReset() {
  const now = Date.now();
  const btnReset = document.getElementById("btnReset");
  /* 页内双击确认：彻底避开手机 Captive Portal 认证页禁用 window.confirm() 导致按键无响应的问题 */
  if (now > resetConfirmUntil) {
    resetConfirmUntil = now + 4000;
    btnReset.classList.add("arming");
    btnReset.textContent = "再次点击确认复位 (4s)";
    showToast("请确认机械臂已回正，4秒内再点一次立即复位");
    if (resetConfirmTimer) clearTimeout(resetConfirmTimer);
    resetConfirmTimer = setTimeout(clearResetConfirm, 4100);
    return;
  }
  clearResetConfirm();
  try {
    const res = await fetch("/api/reset", { method: "POST" });
    if (res.ok) {
      resetNoticeUntil = Date.now() + 2500;
      const guideTip = document.getElementById("guideTip");
      guideTip.className = "guide-tip warn show";
      guideTip.textContent = "已发送复位指令，等待小车重启就绪...";
      showToast("已发送复位指令，等待小车重启就绪...");
      setTimeout(pollStatus, 120);
    } else {
      showToast("复位指令失败 (" + res.status + ")");
    }
  } catch (e) {
    showToast("网络通信异常");
  }
}

async function triggerEstop() {
  try {
    const res = await fetch("/api/estop", { method: "POST" });
    if (res.ok) {
      showToast("已下发紧急急停指令！");
      setTimeout(pollStatus, 80);
    } else {
      showToast("急停请求失败 (" + res.status + ")");
    }
  } catch (e) {
    showToast("急停通信异常，请检查 Wi-Fi");
  }
}

pollStatus();
setInterval(pollStatus, 300);
</script>
</body>
</html>
)rawliteral";
