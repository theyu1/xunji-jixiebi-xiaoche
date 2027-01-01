#pragma once
#include <pgmspace.h>

static const char WEB_UI_HTML[] PROGMEM = R"rawliteral(<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no,viewport-fit=cover">
<title>AGV 无线控制端</title>
<style>
:root{--bg:#f4f7fb;--c:#fff;--cs:#f8fafc;--cg:linear-gradient(155deg,#fff,#f0f6ff);--bd:rgba(15,23,42,.08);--sh:0 8px 24px rgba(15,23,42,.05);--tx:#0f172a;--mu:#64748b;--m2:#94a3b8;--bl:#2563eb;--bls:rgba(37,99,235,.1);--bld:#1d4ed8;--gr:#059669;--grs:rgba(5,150,105,.12);--grd:#047857;--rd:#dc2626;--rds:rgba(220,38,38,.12);--am:#d97706;--ams:rgba(217,119,6,.13);--dk:rgba(255,255,255,.85);--db:rgba(15,23,42,.09);--in:#fff;--tk:#e2e8f0}
[data-theme="dark"]{--bg:#090d16;--c:#121826;--cs:#182133;--cg:linear-gradient(155deg,#131b2e,#0f1a33);--bd:rgba(148,163,184,.14);--sh:0 10px 28px rgba(0,0,0,.35);--tx:#f1f5f9;--mu:#94a3b8;--m2:#64748b;--bl:#3b82f6;--bls:rgba(59,130,246,.18);--bld:#60a5fa;--gr:#10b981;--grs:rgba(16,185,129,.18);--grd:#34d399;--rd:#ef4444;--rds:rgba(239,68,68,.2);--am:#f59e0b;--ams:rgba(245,158,11,.2);--dk:rgba(15,23,42,.82);--db:rgba(148,163,184,.16);--in:#0d1320;--tk:#243046}
*{box-sizing:border-box;-webkit-tap-highlight-color:transparent}
html,body{margin:0;padding:0;background:var(--bg);color:var(--tx);font-family:-apple-system,BlinkMacSystemFont,"PingFang SC","Microsoft YaHei",Arial,sans-serif}
body{padding:14px 14px calc(96px + env(safe-area-inset-bottom,0px))}
.num{font-variant-numeric:tabular-nums}
.wrap{max-width:480px;margin:0 auto}
.bar,.br,.tr,.ht,.mh,.mt,.tk,.sl{display:flex;align-items:center}
.bar,.ht,.mh,.mt,.tk{justify-content:space-between}
.bar{gap:10px;margin-bottom:14px}
.br{gap:9px;min-width:0}
.bic{width:34px;height:34px;border-radius:11px;background:linear-gradient(135deg,#2563eb,#0ea5e9);display:flex;align-items:center;justify-content:center;color:#fff;flex-shrink:0;box-shadow:0 4px 12px rgba(37,99,235,.28)}
.bt{font-size:16px;font-weight:800;white-space:nowrap;overflow:hidden;text-overflow:ellipsis}
.tr{gap:8px;flex-shrink:0}
.pl{display:inline-flex;align-items:center;gap:6px;padding:6px 11px;border-radius:999px;font-size:12px;font-weight:700;line-height:1;white-space:nowrap}
.pl .d{width:7px;height:7px;border-radius:50%;flex-shrink:0}
.po{background:var(--grs);color:var(--grd)}.po .d{background:var(--gr);box-shadow:0 0 0 3px rgba(16,185,129,.22);animation:pu 2s infinite}
.pf{background:var(--ams);color:var(--am)}.pf .d{background:var(--am)}
.pg{background:rgba(148,163,184,.16);color:var(--mu)}.pg .d{background:var(--m2)}
@keyframes pu{0%,100%{opacity:1;transform:scale(1)}50%{opacity:.5;transform:scale(.82)}}
.tb{width:34px;height:34px;border-radius:50%;border:1px solid var(--bd);background:var(--c);color:var(--tx);display:inline-flex;align-items:center;justify-content:center;cursor:pointer;box-shadow:var(--sh);padding:0}
.bento{display:grid;grid-template-columns:1fr;gap:14px}
.col{display:flex;flex-direction:column;gap:14px}
@media(min-width:760px){.wrap{max-width:960px}.bento{grid-template-columns:1fr 1fr;align-items:start}}
.cd{background:var(--c);border:1px solid var(--bd);border-radius:21px;padding:16px;box-shadow:var(--sh)}
.cc{background:var(--cg)}
.st{font-size:13px;font-weight:800;color:var(--mu);letter-spacing:.3px;margin-bottom:12px}
.hc{background:radial-gradient(circle at 88% 12%,rgba(56,189,248,.22),transparent 46%),linear-gradient(145deg,#0f172a,#172554);color:#f8fafc;border:1px solid rgba(148,163,184,.18);box-shadow:0 12px 30px rgba(15,23,42,.22)}
.ht{gap:10px;margin-bottom:10px}
.cp{display:inline-flex;align-items:center;padding:6px 12px;border-radius:999px;font-size:13px;font-weight:800;background:rgba(148,163,184,.24);color:#e2e8f0}
.cp.c1{background:linear-gradient(135deg,#2563eb,#3b82f6);color:#fff}
.cp.c2{background:linear-gradient(135deg,#059669,#10b981);color:#fff}
.cp.pd{background:linear-gradient(135deg,#0284c7,#06b6d4);color:#fff}
.cp.es{background:linear-gradient(135deg,#dc2626,#ef4444);color:#fff}
.sc{font-family:ui-monospace,Menlo,Consolas,monospace;font-size:13px;font-weight:700;color:#93c5fd;background:rgba(15,23,42,.45);border:1px solid rgba(148,163,184,.22);padding:4px 9px;border-radius:999px}
.sn{font-size:23px;font-weight:800;line-height:1.25;margin:2px 0 14px;color:#fff;word-break:break-word}
.sn.es{color:#fca5a5}
.pr{display:flex;align-items:center;justify-content:space-between;margin:0 0 14px;padding:0 2px}
.pn{display:flex;flex-direction:column;align-items:center;gap:5px}
.pc{width:11px;height:11px;border-radius:50%;background:rgba(148,163,184,.28);border:2px solid rgba(148,163,184,.45)}
.plb{font-size:10px;font-weight:700;color:#94a3b8;white-space:nowrap}
.pln{flex:1;height:0;border-top:2px dashed rgba(148,163,184,.28);margin:-15px 3px 0}
.pln.dn{border-top-style:solid;border-top-color:#38bdf8}
.pn.dn .pc{background:#38bdf8;border-color:#38bdf8}.pn.dn .plb{color:#cbd5e1}
.pn.ac .pc{background:#38bdf8;border-color:#e0f2fe;box-shadow:0 0 0 4px rgba(56,189,248,.32);transform:scale(1.16)}.pn.ac .plb{color:#fff}
.pn.er .pc{background:#ef4444;border-color:#fecaca;box-shadow:0 0 0 4px rgba(239,68,68,.38)}.pn.er .plb{color:#fca5a5}
.mb{background:rgba(15,23,42,.42);border:1px solid rgba(148,163,184,.16);border-radius:14px;padding:8px 10px 6px}
.mh{font-size:11px;color:#94a3b8;margin-bottom:4px;font-weight:600}
.ms{width:100%;height:auto;display:block;max-height:110px}
.mg{display:grid;grid-template-columns:1fr 1fr;gap:10px}
.mbt{border:1.5px solid var(--bd);border-radius:16px;background:var(--c);padding:14px 12px;text-align:left;cursor:pointer;color:var(--tx);min-height:74px}
.mbt:active:not(:disabled),.sbt:active:not(:disabled),.pb:active,.db:active:not(:disabled),.tb:active{transform:scale(.97)}
.mbt:disabled{opacity:.5;cursor:not-allowed}
.mt{margin-bottom:4px}.mm{font-size:17px;font-weight:800}.msu{font-size:12px;color:var(--mu);font-weight:600}
.mc{width:18px;height:18px;border-radius:50%;border:2px solid var(--m2);display:inline-flex;align-items:center;justify-content:center}
.mc::after{content:"";width:8px;height:8px;border-radius:50%;background:transparent}
.mbt.a1{border-color:var(--bl);background:var(--bls);box-shadow:0 0 0 2px rgba(37,99,235,.15)}.mbt.a1 .mm,.mbt.a1 .msu{color:var(--bld)}.mbt.a1 .mc{border-color:var(--bl)}.mbt.a1 .mc::after{background:var(--bl)}
.mbt.a2{border-color:var(--gr);background:var(--grs);box-shadow:0 0 0 2px rgba(5,150,105,.15)}.mbt.a2 .mm,.mbt.a2 .msu{color:var(--grd)}.mbt.a2 .mc{border-color:var(--gr)}.mbt.a2 .mc::after{background:var(--gr)}
.tp{margin-top:10px;padding:8px 12px;border-radius:999px;font-size:12px;font-weight:700;display:none}
.tp.sh{display:block}.tp.in{background:var(--bls);color:var(--bld)}.tp.ok{background:var(--grs);color:var(--grd)}.tp.wn{background:var(--ams);color:var(--am)}
.sbt{width:100%;margin-top:12px;height:52px;border:none;border-radius:999px;background:linear-gradient(135deg,#10b981,#059669);color:#fff;font-size:16px;font-weight:800;cursor:pointer;box-shadow:0 6px 16px rgba(5,150,105,.28);display:flex;align-items:center;justify-content:center;gap:8px}
.sbt:disabled{background:var(--tk);color:var(--m2);box-shadow:none;cursor:not-allowed}
.tg{display:grid;grid-template-columns:1fr 1fr;gap:10px}
.bx{background:var(--cs);border:1px solid var(--bd);border-radius:16px;padding:12px}
.bx.w{grid-column:span 2}
.tk{font-size:11px;font-weight:700;color:var(--mu);margin-bottom:6px;gap:6px}
.tv{font-size:16px;font-weight:800;display:flex;align-items:center;gap:7px;line-height:1.25}
.hl{width:12px;height:12px;border-radius:50%;flex-shrink:0}
.ok{color:var(--grd)}.wn{color:var(--am)}.er{color:var(--rd)}
.bw{position:relative;height:7px;background:var(--tk);border-radius:999px;margin-top:9px}
.bf{height:100%;border-radius:999px;background:var(--gr);width:100%;transition:width .2s}
.bm{position:absolute;left:27.8%;top:-3px;width:2px;height:13px;background:var(--am);border-radius:2px}
.bl{display:flex;justify-content:space-between;font-size:10px;color:var(--m2);margin-top:4px;font-weight:600}
.sr{display:flex;flex-wrap:wrap;gap:7px}
.ch{flex:1 1 auto;min-width:84px;display:inline-flex;align-items:center;justify-content:space-between;gap:6px;padding:7px 10px;border-radius:11px;background:var(--c);border:1px solid var(--bd);font-size:12px;font-weight:700}
.ch .k{color:var(--mu);font-weight:600}
.cm{font-size:13px;font-weight:700;display:flex;align-items:center;flex-wrap:wrap;gap:6px;margin-bottom:4px}
.cs{font-size:12px;color:var(--mu);font-weight:600;margin-bottom:8px}
.rl{position:relative;height:16px;background:var(--tk);border-radius:999px;overflow:hidden}
.rdb{position:absolute;left:46.875%;width:6.25%;top:0;bottom:0;background:rgba(16,185,129,.26)}
.rmd{position:absolute;left:50%;top:0;bottom:0;width:2px;background:var(--m2);transform:translateX(-1px)}
.rdt{position:absolute;top:50%;left:50%;width:12px;height:12px;border-radius:50%;background:var(--bl);border:2px solid #fff;box-shadow:0 1px 4px rgba(0,0,0,.3);transform:translate(-50%,-50%);transition:left .18s}
details.cd{padding:0;overflow:hidden}
details.cd summary{list-style:none;cursor:pointer;padding:15px 16px;display:flex;align-items:center;justify-content:space-between;gap:8px}
details.cd summary::-webkit-details-marker{display:none}
.sl{gap:8px;font-size:13px;font-weight:800}.cv{transition:transform .2s;color:var(--mu)}
details[open] .cv{transform:rotate(180deg)}
.md{padding:0 16px 16px;border-top:1px solid var(--bd)}
.m3{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;margin-top:12px}
.m4{grid-template-columns:repeat(4,1fr)}
.mc2{background:var(--cs);border:1px solid var(--bd);border-radius:12px;padding:8px 6px;text-align:center}
.mc2 .k{font-size:10px;color:var(--mu);font-weight:700;margin-bottom:2px}.mc2 .v{font-size:14px;font-weight:800}
.ml{display:flex;gap:8px;margin-top:10px}
.it{height:38px;border:1px solid var(--bd);border-radius:999px;padding:0 12px;font-size:13px;font-weight:700;color:var(--tx);background:var(--in);min-width:0;flex:1}
.ip{flex:0 0 88px;width:88px;text-align:center}
.pb{height:38px;padding:0 14px;border:none;border-radius:999px;font-size:12px;font-weight:800;color:#fff;background:var(--bl);cursor:pointer;flex:1}
.pb.s{background:#64748b}.pb.o{background:var(--gr)}
.dw{position:fixed;left:0;right:0;bottom:0;z-index:50;padding:8px 14px calc(10px + env(safe-area-inset-bottom,0px));pointer-events:none}
.dk{max-width:520px;margin:0 auto;pointer-events:auto;display:flex;gap:10px;padding:8px;border-radius:999px;background:var(--dk);border:1px solid var(--db);-webkit-backdrop-filter:blur(14px);backdrop-filter:blur(14px);box-shadow:0 10px 30px rgba(15,23,42,.18)}
.db{height:50px;border:none;border-radius:999px;color:#fff;font-size:15px;font-weight:800;cursor:pointer;display:flex;align-items:center;justify-content:center}
.dr{flex:2;background:linear-gradient(135deg,#f59e0b,#d97706);box-shadow:0 4px 12px rgba(217,119,6,.28)}
.dr.arm{background:linear-gradient(135deg,#ea580c,#c2410c)}.dr:disabled{background:var(--tk);color:var(--m2);box-shadow:none;cursor:not-allowed}
.de{flex:3;background:linear-gradient(135deg,#ef4444,#dc2626);font-size:16px;box-shadow:0 5px 16px rgba(220,38,38,.36)}
.ts{position:fixed;left:50%;bottom:calc(82px + env(safe-area-inset-bottom,0px));transform:translate(-50%,8px);background:rgba(15,23,42,.92);color:#fff;padding:9px 16px;border-radius:999px;font-size:13px;font-weight:700;opacity:0;pointer-events:none;transition:opacity .18s,transform .18s;z-index:80;max-width:90vw;white-space:nowrap;overflow:hidden;text-overflow:ellipsis}
.ts.sh{opacity:1;transform:translate(-50%,0)}
</style>
</head>
<body>
<div class="wrap">
<header class="bar">
<div class="br"><div class="bic"><svg width="19" height="19" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.2" stroke-linecap="round"><path d="M3 7h4a3 3 0 0 1 3 3v4a3 3 0 0 0 3 3h8"/><circle cx="5" cy="7" r="2" fill="currentColor"/><circle cx="19" cy="17" r="2" fill="currentColor"/></svg></div><div class="bt">AGV 无线控制端</div></div>
<div class="tr">
<div id="linkPill" class="pl pf"><span class="d"></span><span id="linkText" class="num">STM32 离线</span></div>
<button class="tb" type="button" onclick="toggleTheme()" aria-label="切换主题">
<svg id="icSun" width="16" height="16" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round"><circle cx="12" cy="12" r="4"/><path d="M12 2v2M12 20v2M4.9 4.9l1.4 1.4M17.7 17.7l1.4 1.4M2 12h2M20 12h2M4.9 19.1l1.4-1.4M17.7 6.3l1.4-1.4"/></svg>
<svg id="icMoon" width="15" height="15" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" style="display:none"><path d="M21 12.8A9 9 0 1 1 11.2 3 7 7 0 0 0 21 12.8z"/></svg>
</button>
</div>
</header>
<main class="bento">
<div class="col">
<section class="cd hc">
<div class="ht"><div id="carBadge" class="cp">离线</div><div id="stateCode" class="sc num">--</div></div>
<div id="stateName" class="sn">等待 STM32 响应...</div>
<div class="pr" id="progBar">
<div class="pn"><span class="pc"></span><span class="plb">起点</span></div><div class="pln"></div>
<div class="pn"><span class="pc"></span><span class="plb">CP1</span></div><div class="pln"></div>
<div class="pn"><span class="pc"></span><span class="plb">CP2</span></div><div class="pln"></div>
<div class="pn"><span class="pc"></span><span class="plb">CP3</span></div><div class="pln"></div>
<div class="pn"><span class="pc"></span><span class="plb">CP3.5</span></div><div class="pln"></div>
<div class="pn"><span class="pc"></span><span class="plb">CP4</span></div><div class="pln"></div>
<div class="pn"><span class="pc"></span><span class="plb">终点</span></div>
</div>
<div class="mb">
<div class="mh"><span>通道① 实时轨迹</span><span id="mapPose" class="num">X 0 · Y 0</span></div>
<svg class="ms" viewBox="-300 -1650 6400 3300">
<g fill="none" stroke-width="70" stroke-linecap="round">
<path id="trk1" d="M0-1400H750A300 300 0 0 1 1050-1100V-300A300 300 0 0 0 1350 0H4450A300 300 0 0 0 4750-300V-1100A300 300 0 0 1 5050-1400H5800" stroke="rgba(148,163,184,.26)"/>
<path id="trk2" d="M0 1400H750A300 300 0 0 0 1050 1100V300A300 300 0 0 1 1350 0H4450A300 300 0 0 1 4750 300V1100A300 300 0 0 0 5050 1400H5800" stroke="rgba(148,163,184,.26)"/>
</g>
<g fill="rgba(226,232,240,.45)">
<circle cx="500" cy="-1400" r="65"/><circle cx="1050" cy="-560" r="65"/><circle cx="4750" cy="-560" r="65"/><circle cx="5800" cy="-1400" r="65"/>
<circle cx="500" cy="1400" r="65"/><circle cx="1050" cy="560" r="65"/><circle cx="4750" cy="560" r="65"/><circle cx="5800" cy="1400" r="65"/>
<circle cx="1600" cy="0" r="70"/><circle cx="4200" cy="0" r="70"/>
</g>
<circle id="agvGlow" cx="0" cy="-1400" r="240" fill="rgba(56,189,248,.28)"/>
<circle id="agvDot" cx="0" cy="-1400" r="115" fill="#38bdf8" stroke="#fff" stroke-width="45"/>
</svg>
</div>
</section>
<section class="cd cc">
<div class="st">模式切换与发车 · 通道①</div>
<div class="mg">
<button id="btnCar1" class="mbt" type="button" onclick="setCarMode(1)" disabled><div class="mt"><span class="mm">小车 1</span><span class="mc"></span></div><div class="msu">上方产线</div></button>
<button id="btnCar2" class="mbt" type="button" onclick="setCarMode(2)" disabled><div class="mt"><span class="mm">小车 2</span><span class="mc"></span></div><div class="msu">下方产线</div></button>
</div>
<div id="guideTip" class="tp wn sh">仅发车前等待态可切换，发车后已自动锁定</div>
<button id="btnStart" class="sbt" type="button" onclick="triggerStart()" disabled><svg width="16" height="16" viewBox="0 0 24 24" fill="currentColor"><polygon points="6,4 20,12 6,20"/></svg><span>确认发车 START</span></button>
</section>
</div>
<div class="col">
<section class="cd">
<div class="st">实时遥测</div>
<div class="tg">
<div class="bx"><div class="tk">目标颜色</div><div id="valColor" class="tv">--</div></div>
<div class="bx">
<div class="tk"><span>激光避障</span><span id="gateTag" class="num">--</span></div>
<div id="valGate" class="tv num">--</div>
<div class="bw"><div id="vlBar" class="bf"></div><div class="bm"></div></div>
<div class="bl num"><span>0</span><span>500mm</span><span>1.8m</span></div>
</div>
<div class="bx w">
<div class="tk">链路与传感器</div>
<div class="sr">
<div class="ch"><span class="k">8路循迹</span><span id="valLine">--</span></div>
<div class="ch"><span class="k">底盘编码器</span><span id="valEnc">--</span></div>
<div class="ch"><span class="k">控制回执</span><span id="valRxCmds" class="num">--</span></div>
</div>
</div>
<div class="bx w">
<div class="tk"><span>CP2 视觉对正</span><span id="cp2Phase" class="num">待进入</span></div>
<div id="valSlot" class="cm">待进入 CP2</div>
<div id="valAlign" class="cs num">位移 0 mm · 偏航 0.0° · 偏差 0 px</div>
<div class="rl"><div class="rdb"></div><div class="rmd"></div><div id="cp2Dot" class="rdt"></div></div>
<div class="bl num"><span>-160px</span><span id="cp2GoalLbl">目标 0px (±10)</span><span>+160px</span></div>
</div>
</div>
</section>
<details class="cd" id="mcdDetails">
<summary><span class="sl"><svg class="cv" width="16" height="16" viewBox="0 0 24 24" fill="none" stroke="currentColor" stroke-width="2.4" stroke-linecap="round"><polyline points="6 9 12 15 18 9"/></svg><span>NX MCD 数字孪生</span></span><span id="mcdPill" class="pl pg"><span class="d"></span><span id="mcdState" class="num">已关闭</span></span></summary>
<div class="md">
<div class="m3 num">
<div class="mc2"><div class="k">X (mm)</div><div id="mX" class="v">0</div></div>
<div class="mc2"><div class="k">Y (mm)</div><div id="mY" class="v">0</div></div>
<div class="mc2"><div class="k">θ (deg)</div><div id="mTh" class="v">0°</div></div>
</div>
<div class="m3 m4 num">
<div class="mc2"><div class="k">Base</div><div id="mB" class="v">0°</div></div>
<div class="mc2"><div class="k">Big</div><div id="mL" class="v">90°</div></div>
<div class="mc2"><div class="k">Small</div><div id="mS" class="v">0°</div></div>
<div class="mc2"><div class="k">Grip</div><div id="mG" class="v">0</div></div>
</div>
<div class="ml">
<input id="mcdIp" class="it num" type="text" value="192.168.4.1" readonly>
<input id="mcdPort" class="it ip num" type="number" min="1" max="65535" placeholder="5000">
</div>
<div class="ml">
<button class="pb" type="button" onclick="saveMcdCfg()">应用端口</button>
<button id="btnMcdToggle" class="pb s" type="button" onclick="toggleMcd()">暂停服务</button>
</div>
</div>
</details>
</div>
</main>
</div>
<div class="dw"><div class="dk">
<button id="btnReset" class="db dr" type="button" onclick="triggerReset()" disabled>复位重启</button>
<button id="btnEstop" class="db de" type="button" onclick="triggerEstop()">紧急急停 ESTOP</button>
</div></div>
<div id="toast" class="ts"></div>
<script>
const SM="开机初始化|等待压起点黑框|脱离起点框|驶向CP1|CP1刹车|CP1转臂扫码|CP1扫码中|CP1底座回正|离开CP1|CP1过90°弯|驶向CP2|CP2刹车|CP2转臂取料|CP2视觉对正|CP2抓取中|离开CP2|CP2驶向CP3|CP3刹车|离开CP3|通道1中间直道|CP3.5刹车|CP3.5切锁线|驶向CP4放料|CP4刹车|CP4放料中|离开CP4|驶向终点停车位|终点刹车|任务完成".split("|");
const STATE_MAP={99:"紧急急停"};SM.forEach((v,i)=>STATE_MAP[i]=v);
const COLOR_MAP={1:{n:"红色",s:"红",h:"#dc2626",g:"rgba(220,38,38,.25)"},2:{n:"绿色",s:"绿",h:"#059669",g:"rgba(5,150,105,.25)"},3:{n:"蓝色",s:"蓝",h:"#2563eb",g:"rgba(37,99,235,.25)"}};
const SLOT_MAP={1:"S1(左)",2:"S2(中)",3:"S3(右)"};
const CP2_PHASE_MAP={1:"定工位",2:"停稳采样",3:"有界点动",4:"已锁定"};
const CP2_NOTE_MAP={0:"",1:"定位超时兜底",2:"视觉短丢兜底",3:"对正超时兜底",4:"限距兜底",5:"停滞兜底"};
let polling=false,tTmr=null,rNot=0,rCfm=0,rTmr=null,mcdEn=true;
const $=id=>document.getElementById(id),tx=(id,v)=>{const e=$(id);if(e)e.textContent=v;},ih=(id,v)=>{const e=$(id);if(e)e.innerHTML=v;};
function applyTheme(t){const d=t==="dark";document.documentElement.setAttribute("data-theme",d?"dark":"light");$("icSun").style.display=d?"none":"block";$("icMoon").style.display=d?"block":"none";}
function toggleTheme(){const n=document.documentElement.getAttribute("data-theme")==="dark"?"light":"dark";applyTheme(n);try{localStorage.setItem("agv_theme",n);}catch(e){}}
(()=>{let t="light";try{const s=localStorage.getItem("agv_theme");if(s==="dark"||s==="light")t=s;}catch(e){}applyTheme(t);})();
function showToast(m){const e=$("toast");if(!e)return;e.textContent=m;e.classList.add("sh");if(tTmr)clearTimeout(tTmr);tTmr=setTimeout(()=>e.classList.remove("sh"),1800);}
function stepOf(s){return s<=2?0:s<=7?1:s<=14?2:s<=17?3:s<=20?4:s<=24?5:6;}
function renderProg(on,s){
  const ns=document.querySelectorAll("#progBar .pn"),ls=document.querySelectorAll("#progBar .pln"),es=s===99,dn=on&&s===28,ix=on?(es?0:stepOf(s)):-1;
  ns.forEach((n,i)=>{n.className="pn"+(!on?"":es?(i===0?" er":""):(dn||i<ix?" dn":i===ix?" ac":""));});
  ls.forEach((l,i)=>{l.className="pln"+(on&&!es&&(dn||i<ix)?" dn":"");});
}
function renderMap(d){
  const c2=d.car_mode===2,col=c2?"#34d399":"#60a5fa";
  $("trk1").setAttribute("stroke",(!c2&&d.online)?"rgba(96,165,250,.85)":"rgba(148,163,184,.22)");
  $("trk2").setAttribute("stroke",(c2&&d.online)?"rgba(52,211,153,.85)":"rgba(148,163,184,.22)");
  const mx=Number(d.mcd_x)||0,my=Number(d.mcd_y)||0,cx=Math.max(-200,Math.min(6000,mx)),cy=Math.max(-1550,Math.min(1550,-my));
  const dt=$("agvDot"),gl=$("agvGlow");
  dt.setAttribute("cx",cx);dt.setAttribute("cy",cy);gl.setAttribute("cx",cx);gl.setAttribute("cy",cy);
  dt.setAttribute("fill",d.state===99?"#ef4444":col);
  gl.setAttribute("fill",d.state===99?"rgba(239,68,68,.34)":(c2?"rgba(52,211,153,.28)":"rgba(96,165,250,.28)"));
  tx("mapPose","X "+mx+" · Y "+my);
}
function renderMcd(d){
  if(typeof d.mcd_enable==="undefined")return;
  mcdEn=!!d.mcd_enable;
  const pl=$("mcdPill"),bt=$("btnMcdToggle"),n=d.mcd_tx||0;
  if(!mcdEn){pl.className="pl pg";tx("mcdState","已关闭 · "+n);bt.className="pb o";bt.textContent="开启服务";}
  else if(d.mcd_conn){pl.className="pl po";tx("mcdState","已连接 · "+n);bt.className="pb s";bt.textContent="暂停服务";}
  else{pl.className="pl pf";tx("mcdState","重连中 · "+n);bt.className="pb s";bt.textContent="暂停服务";}
  tx("mX",d.mcd_x||0);tx("mY",d.mcd_y||0);tx("mTh",(d.mcd_th||0)+"°");
  tx("mB",(d.mcd_b||0)+"°");tx("mL",(typeof d.mcd_l==="number"?d.mcd_l:90)+"°");tx("mS",(d.mcd_s||0)+"°");tx("mG",d.mcd_g||0);
  const ip=$("mcdIp"),pt=$("mcdPort");
  if(document.activeElement!==ip&&d.mcd_ip)ip.value=d.mcd_ip;
  if(document.activeElement!==pt&&d.mcd_port)pt.value=String(d.mcd_port);
}
function renderStatus(d){
  d=d||{};
  const on=!!d.online,st=Number(d.state)||0,ms=!!d.mode_selected,ar=!!d.start_armed,ws=on&&st===1&&!ms,es=on&&st===99;
  $("linkPill").className="pl "+(on?"po":"pf");
  tx("linkText",on?("STM32 在线 · "+(d.age_ms||0)+"ms"):"STM32 离线");
  const bg=$("carBadge"),sn=$("stateName");
  if(!on){bg.className="cp";bg.textContent="离线";tx("stateCode","--");sn.className="sn";sn.textContent="未收到 STM32 状态帧";}
  else{
    bg.className="cp "+(es?"es":ws?"pd":d.car_mode===2?"c2":"c1");
    bg.textContent=es?(d.car_mode===2?"小车 2 · 急停":"小车 1 · 急停"):ws?"待选模式":(d.car_mode===2?"小车 2 · 下方":"小车 1 · 上方");
    tx("stateCode","#"+(st<10?"0"+st:st));sn.className="sn"+(es?" es":"");sn.textContent=STATE_MAP[st]||("未知 ("+st+")");
  }
  renderProg(on,st);renderMap(d);renderMcd(d);
  const sw=on&&d.can_switch===1,cs=on&&st===1&&ms&&!ar;
  $("btnCar1").disabled=!sw;$("btnCar2").disabled=!sw;
  $("btnCar1").className="mbt"+(on&&!ws&&d.car_mode===1?" a1":"");
  $("btnCar2").className="mbt"+(on&&!ws&&d.car_mode===2?" a2":"");
  $("btnStart").disabled=!cs;$("btnReset").disabled=!on;
  const tp=$("guideTip");
  if(Date.now()<rNot){tp.className="tp wn sh";tp.textContent="复位重启中，等待主控上线...";}
  else if(!on||!sw){tp.className="tp wn sh";tp.textContent=on?"运行中模式已锁定":"等待 STM32 上线后选择模式";}
  else if(st===1&&!ms){tp.className="tp in sh";tp.textContent="第 1 步：请选择小车 1 或小车 2";}
  else if(st===1&&ms&&!ar){tp.className="tp ok sh";tp.textContent="第 2 步：确认压上起点黑框后点击发车";}
  else if(st===1&&ar){tp.className="tp ok sh";tp.textContent="已授权发车，等待压上起点黑框...";}
  else tp.className="tp";
  if(!on){tx("valColor","--");tx("valGate","--");tx("gateTag","--");$("vlBar").style.width="0%";tx("valLine","--");tx("valEnc","--");tx("valRxCmds","--");tx("valSlot","--");tx("cp2Phase","离线");tx("valAlign","位移 -- · 偏航 -- · 偏差 --");$("cp2Dot").style.left="50%";return;}
  const ci=COLOR_MAP[d.target_color];
  ih("valColor",ci?('<span class="hl" style="background:'+ci.h+';box-shadow:0 0 0 4px '+ci.g+'"></span>'+ci.n+' ('+d.target_color+')'):("未知 ("+d.target_color+")"));
  const br=$("vlBar");
  if(!d.vl53_online){ih("valGate",'<span class="er">激光离线</span>');tx("gateTag","离线");br.style.width="0%";br.style.background="var(--rd)";}
  else{
    const mm=Number(d.vl53_mm)||0,dt=mm>=8000?">1.8m":(mm+" mm"),pc=Math.max(4,Math.min(100,(mm>=8000?1800:mm)/18));
    ih("valGate",'<span class="'+(d.gate_paused?"wn":"ok")+'">'+dt+'</span>');
    ih("gateTag",d.gate_paused?'<span class="wn">停等</span>':'<span class="ok">通行</span>');
    br.style.width=pc.toFixed(1)+"%";br.style.background=d.gate_paused?"var(--rd)":(mm<=550?"var(--am)":"var(--gr)");
  }
  ih("valLine",d.line_online?'<span class="ok">在线</span>':'<span class="er">离线</span>');
  ih("valEnc",d.enc_online?'<span class="ok">在线</span>':'<span class="er">离线</span>');
  tx("valRxCmds",d.rx_cmds||0);
  tx("cp2Phase",CP2_PHASE_MAP[d.cp2_phase]||"待进入");
  if(!d.cp2_slot&&!d.cp2_phase){tx("valSlot","待进入 CP2");}
  else{
    const sT=SLOT_MAP[d.cp2_slot]||"未定",ai=COLOR_MAP[d.cp2_anchor],nt=CP2_NOTE_MAP[d.cp2_note]||"";
    ih("valSlot",sT+(ai?' · <span class="hl" style="width:9px;height:9px;background:'+ai.h+'"></span>盯'+ai.s:" · 无锚点")+(nt?' <span class="wn" style="font-size:11px">['+nt+']</span>':""));
  }
  const yw=((d.cp2_yaw_x10||0)/10).toFixed(1),ys=d.cp2_yaw_x10>0?"+":"",gl=Number(d.cp2_goal_cx)||0,dx=Number(d.align_dx)||0,er=(gl>0&&dx>0)?(dx-gl):0;
  tx("valAlign","位移 "+(d.align_mm||0)+" mm · 偏航 "+ys+yw+"° · 偏差 "+(er>0?"+":"")+er+" px");
  tx("cp2GoalLbl","目标 "+gl+"px (±10)");
  const cp=Math.max(-160,Math.min(160,er)),dot=$("cp2Dot");
  dot.style.left=(50+(cp/160)*50).toFixed(1)+"%";
  dot.style.background=(gl>0&&dx>0)?(Math.abs(er)<=10?"var(--gr)":"var(--am)"):"var(--m2)";
}
async function pollStatus(){if(polling)return;polling=true;try{const r=await fetch("/api/status",{cache:"no-store"});if(r.ok)renderStatus(await r.json());}catch(e){renderStatus({online:false});}finally{polling=false;}}
async function postApi(u,m,ms){try{const r=await fetch(u,{method:"POST"});if(r.ok){showToast(m);setTimeout(pollStatus,ms||80);}else showToast("请求失败 ("+r.status+")");return r.ok;}catch(e){showToast("网络通信异常");return false;}}
function setCarMode(c){postApi("/api/mode?car="+c,"已下发：切换小车 "+c,80);}
function triggerStart(){postApi("/api/start","已下发：确认发车 START",80);}
function triggerEstop(){postApi("/api/estop","已下发紧急急停指令！",80);}
function saveMcdCfg(){const p=parseInt(($("mcdPort").value||"").trim(),10);if(!p||p<1||p>65535){showToast("请输入有效端口 (1~65535)");return;}postApi("/api/mcd?port="+encodeURIComponent(p)+"&enable=1","已应用监听端口 "+p,100);}
function toggleMcd(){const e=mcdEn?"0":"1";postApi("/api/mcd?enable="+e,e==="1"?"已开启 MCD 服务":"已暂停 MCD 服务",100);}
function clearReset(){rCfm=0;if(rTmr){clearTimeout(rTmr);rTmr=null;}const b=$("btnReset");if(b){b.classList.remove("arm");b.textContent="复位重启";}}
async function triggerReset(){
  const n=Date.now(),b=$("btnReset");
  if(n>rCfm){rCfm=n+4000;b.classList.add("arm");b.textContent="再点确认 4s";showToast("请确认机械臂已回正，4秒内再点一次复位");if(rTmr)clearTimeout(rTmr);rTmr=setTimeout(clearReset,4100);return;}
  clearReset();
  if(await postApi("/api/reset","已发送复位指令，等待重启...",120)){rNot=Date.now()+2500;const t=$("guideTip");t.className="tp wn sh";t.textContent="复位重启中，等待主控上线...";}
}
pollStatus();setInterval(pollStatus,300);
</script>
</body>
</html>
)rawliteral";
