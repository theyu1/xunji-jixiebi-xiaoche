import './style.css';
import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';

import { buildArena } from './scene/arenaBuilder.js';
import { buildParametricAgv } from './scene/agvBuilder.js';
import { probeAndLoadGlb, loadGlbFromFile, classifyGlbMeshes, disposeObject3D } from './scene/glbLoader.js';
import { probeAndLoadDxf, loadDxfFromFile, buildDxfTrackGroup } from './scene/dxfLoader.js';
import { TwinRig } from './twin/twinRig.js';
import { EspClient } from './twin/espClient.js';
import { MockSimulator } from './twin/mockSimulator.js';

const STATE_MAP = {
  0: '开机初始化',
  1: '等待压起点黑框',
  2: '脱离起点框',
  3: '驶向CP1',
  4: 'CP1刹车',
  5: 'CP1转臂扫码',
  6: 'CP1扫码中',
  7: 'CP1底座回正',
  8: '离开CP1',
  9: 'CP1过90°弯',
  10: '驶向CP2',
  11: 'CP2刹车',
  12: 'CP2转臂取料',
  13: 'CP2视觉对正',
  14: 'CP2抓取中',
  15: '离开CP2',
  16: 'CP2驶向CP3',
  17: 'CP3刹车',
  18: '离开CP3',
  19: '通道①中间直道',
  20: 'CP3.5刹车',
  21: 'CP3.5切锁线',
  22: '驶向CP4放料',
  23: 'CP4刹车',
  24: 'CP4放料中',
  25: '离开CP4',
  26: '驶向终点停车位',
  27: '终点刹车',
  28: '任务完成',
  99: '紧急急停',
};

const COLOR_MAP = {
  1: { name: '红色 (1)', short: '红', hex: '#ef4444' },
  2: { name: '绿色 (2)', short: '绿', hex: '#10b981' },
  3: { name: '蓝色 (3)', short: '蓝', hex: '#3b82f6' },
};
const SLOT_MAP = { 1: 'S1(左)', 2: 'S2(中)', 3: 'S3(右)' };
const CP2_PHASE_MAP = { 1: '定工位', 2: '停稳采样', 3: '有界点动', 4: '已锁定' };

/* ======================== Three.js 场景初始化 ======================== */
const viewport = document.getElementById('viewport');
const scene = new THREE.Scene();
scene.background = new THREE.Color(0x07111f);
scene.fog = new THREE.Fog(0x07111f, 12, 26);

const camera = new THREE.PerspectiveCamera(45, window.innerWidth / window.innerHeight, 0.05, 50);
camera.position.set(2.9, 5.2, 5.4);

const renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'high-performance' });
renderer.setSize(window.innerWidth, window.innerHeight);
renderer.setPixelRatio(Math.min(window.devicePixelRatio, 1.5));
renderer.shadowMap.enabled = true;
renderer.shadowMap.type = THREE.PCFSoftShadowMap;
renderer.toneMapping = THREE.ACESFilmicToneMapping;
renderer.toneMappingExposure = 1.1;
viewport.appendChild(renderer.domElement);

const controls = new OrbitControls(camera, renderer.domElement);
controls.enableDamping = true;
controls.dampingFactor = 0.08;
controls.maxPolarAngle = Math.PI * 0.485;
controls.minDistance = 0.5;
controls.maxDistance = 16;
controls.target.set(2.9, 0.1, 0);

/* 工业棚灯光 */
const hemi = new THREE.HemisphereLight(0xdbeafe, 0x1e293b, 0.9);
scene.add(hemi);

const dirLight = new THREE.DirectionalLight(0xffffff, 1.35);
dirLight.position.set(4.5, 8.5, 5.0);
dirLight.castShadow = true;
dirLight.shadow.mapSize.set(1024, 1024);
dirLight.shadow.camera.left = -5;
dirLight.shadow.camera.right = 5;
dirLight.shadow.camera.top = 4;
dirLight.shadow.camera.bottom = -4;
dirLight.shadow.camera.near = 1;
dirLight.shadow.camera.far = 20;
dirLight.shadow.bias = -0.0005;
scene.add(dirLight);

const rimLight = new THREE.DirectionalLight(0x38bdf8, 0.45);
rimLight.position.set(-4, 4, -5);
scene.add(rimLight);

/* 场地与小车 */
const arena = buildArena();
scene.add(arena.root);

const paramAgv = buildParametricAgv();
const twinRig = new TwinRig(scene, paramAgv);

let customArenaObj = null;

/* ======================== 数据源与模式 ======================== */
const espClient = new EspClient();
const mockSim = new MockSimulator();

let dataSource = 'mock'; /* 'mock' | 'esp' */
let latestTelemetry = mockSim.step(0.016);
let espNetOk = false;
let camMode = 'iso';

/* 手动关节测试状态 */
let manualTestOn = false;
const manualArm = { base: 0, big: 90, small: 0, grip: 0 };

/* Toast 提示 */
let toastTimer = null;
function showToast(msg) {
  const el = document.getElementById('toast');
  el.textContent = msg;
  el.classList.add('show');
  if (toastTimer) clearTimeout(toastTimer);
  toastTimer = setTimeout(() => el.classList.remove('show'), 1800);
}

/* ======================== 相机预设 ======================== */
function setCamMode(mode) {
  camMode = mode;
  document.querySelectorAll('.cam-btn').forEach((b) => {
    b.classList.toggle('active', b.dataset.cam === mode);
  });
  if (mode === 'top') {
    camera.position.set(2.9, 8.2, 0.01);
    controls.target.set(2.9, 0, 0);
  } else if (mode === 'iso') {
    camera.position.set(2.9, 4.9, 5.2);
    controls.target.set(2.9, 0.05, 0);
  }
}

const _carPos = new THREE.Vector3();
const _desiredPos = new THREE.Vector3();
const _desiredTgt = new THREE.Vector3();

function updateCameraFollow(dt) {
  if (camMode !== 'follow' && camMode !== 'arm') return;
  twinRig.getWorldPosition(_carPos);
  const yaw = twinRig.curYaw;
  const fwdX = Math.cos(yaw);
  const fwdZ = -Math.sin(yaw);

  if (camMode === 'follow') {
    _desiredPos.set(_carPos.x - fwdX * 1.35, 0.95, _carPos.z - fwdZ * 1.35);
    _desiredTgt.set(_carPos.x + fwdX * 0.25, 0.16, _carPos.z + fwdZ * 0.25);
  } else {
    /* 机械臂特写：位于车体斜上方近距离观察夹爪动作 */
    const sideX = -fwdZ;
    const sideZ = fwdX;
    _desiredPos.set(_carPos.x + sideX * 0.65 - fwdX * 0.35, 0.52, _carPos.z + sideZ * 0.65 - fwdZ * 0.35);
    _desiredTgt.set(_carPos.x, 0.20, _carPos.z);
  }
  const k = 1 - Math.exp(-6 * dt);
  camera.position.lerp(_desiredPos, k);
  controls.target.lerp(_desiredTgt, k);
}

/* ======================== 标定与 GLB 节点绑定 UI ======================== */
function syncCalibInputs() {
  const c = twinRig.calib;
  document.getElementById('calOx').value = c.originX;
  document.getElementById('calOy').value = c.originY;
  document.getElementById('calTh').value = c.thetaOff;
  document.getElementById('calScale').value = c.scale;
  document.getElementById('calLift').value = c.liftY;
  document.getElementById('calYawFix').value = c.yawFix;
}

function bindCalibEvents() {
  const map = [
    ['calOx', 'originX'],
    ['calOy', 'originY'],
    ['calTh', 'thetaOff'],
    ['calScale', 'scale'],
    ['calLift', 'liftY'],
    ['calYawFix', 'yawFix'],
  ];
  for (const [id, key] of map) {
    document.getElementById(id).addEventListener('input', (e) => {
      twinRig.calib[key] = parseFloat(e.target.value) || 0;
      twinRig.applyCustomTransform();
      twinRig.saveCalib();
    });
  }
  document.getElementById('btnScaleMm').addEventListener('click', () => {
    twinRig.calib.scale = 0.001;
    syncCalibInputs();
    twinRig.applyCustomTransform();
    twinRig.saveCalib();
    showToast('已将模型缩放设为 0.001 (mm→m)');
  });
  document.getElementById('btnCalReset').addEventListener('click', () => {
    twinRig.resetCalib();
    syncCalibInputs();
    if (twinRig.groupCounts) renderJointRigUI(twinRig.groupCounts);
    showToast('坐标与缩放标定已重置');
  });
}

function renderJointRigUI(counts) {
  const pillBox = document.getElementById('jointCounts');
  const pivotBox = document.getElementById('pivotEditor');
  if (!counts) {
    pillBox.innerHTML = '当前为内置参数化小车';
    pivotBox.innerHTML = '';
    return;
  }
  const names = [
    ['chassis', '底盘'],
    ['base', '底座'],
    ['bigarm', '大臂'],
    ['smallarm', '小臂'],
    ['wrist', '腕部'],
    ['gripperL', '左指'],
    ['gripperR', '右指'],
  ];
  pillBox.innerHTML = names
    .map(([k, label]) => `<span class="group-pill">${label} (${counts[k] || 0}件)</span>`)
    .join('');

  const pKeys = [
    ['base', 'Base'],
    ['bigarm', 'Big'],
    ['smallarm', 'Small'],
    ['wrist', 'Wrist'],
  ];
  pivotBox.innerHTML = '';
  for (const [k, label] of pKeys) {
    const [px, py, pz] = twinRig.calib.pivots[k];
    const row = document.createElement('div');
    row.className = 'pivot-row';
    row.innerHTML = `
      <span>${label}</span>
      <input type="number" step="0.002" value="${px.toFixed(3)}" data-pk="${k}" data-ax="0" title="X(m)" />
      <input type="number" step="0.002" value="${py.toFixed(3)}" data-pk="${k}" data-ax="1" title="Y(m)" />
      <input type="number" step="0.002" value="${pz.toFixed(3)}" data-pk="${k}" data-ax="2" title="Z(m)" />
    `;
    pivotBox.appendChild(row);
  }
  pivotBox.querySelectorAll('input').forEach((inp) => {
    inp.addEventListener('change', (e) => {
      const pk = e.target.dataset.pk;
      const ax = Number(e.target.dataset.ax);
      twinRig.calib.pivots[pk][ax] = parseFloat(e.target.value) || 0;
      twinRig.rebuildPivotPositions();
      twinRig.saveCalib();
    });
  });
}

function applyCustomAgv(glbScene, label) {
  const { groups, counts, totalMeshes } = classifyGlbMeshes(glbScene);
  twinRig.setCustomAgv(glbScene, groups, counts);
  renderJointRigUI(counts);
  document.getElementById('modelTag').textContent = label;
  document.getElementById('jointDetails').open = true;
  showToast(`已加载 ${label}（${totalMeshes} 网格已归组）`);
}

function applyCustomArena(glbScene, label) {
  if (customArenaObj) {
    scene.remove(customArenaObj);
    disposeObject3D(customArenaObj);
  }
  glbScene.traverse((o) => {
    if (o.isMesh) o.receiveShadow = true;
  });
  customArenaObj = glbScene;
  scene.add(customArenaObj);
  arena.root.visible = false;
  showToast(`已加载场地模型：${label}`);
}

/* ======================== HUD 刷新 ======================== */
function renderHud(d) {
  const isMock = dataSource === 'mock';
  const online = isMock ? true : !!d.online;

  const pill = document.getElementById('connPill');
  const connText = document.getElementById('connText');
  if (isMock) {
    pill.className = 'pill pill-mock';
    connText.textContent = '离线演示模式';
  } else if (online) {
    pill.className = 'pill pill-on';
    connText.textContent = `ESP32 在线 (${d.age_ms ?? 0}ms)`;
  } else {
    pill.className = 'pill pill-off';
    connText.textContent = espNetOk ? 'STM32 离线' : 'ESP32 未连接';
  }

  const st = Number(d.state ?? 0);
  document.getElementById('stateCode').textContent = `#${String(st).padStart(2, '0')}`;
  const stName = document.getElementById('stateName');
  stName.textContent = online ? (STATE_MAP[st] || `状态 ${st}`) : '等待连接...';
  stName.className = 'state-name' + (st === 99 ? ' estop' : '');

  const carBadge = document.getElementById('hudCarTag');
  carBadge.className = 'mini-badge ' + (d.car_mode === 2 ? 'c2' : 'c1');
  carBadge.textContent = d.car_mode === 2 ? '小车 2 · 下方产线' : '小车 1 · 上方产线';

  const cInfo = COLOR_MAP[d.target_color];
  document.getElementById('valColor').innerHTML = cInfo
    ? `<span class="c-dot" style="background:${cInfo.hex}"></span>${cInfo.name}`
    : '--';

  const gateEl = document.getElementById('valGate');
  if (!d.vl53_online) {
    gateEl.innerHTML = '<span class="err-txt">激光离线</span>';
  } else {
    const distTxt = d.vl53_mm >= 8000 ? '>1.8m' : `${d.vl53_mm}mm`;
    gateEl.innerHTML = d.gate_paused
      ? `<span class="warn-txt">停等 (${distTxt})</span>`
      : `<span class="ok-txt">通行 (${distTxt})</span>`;
  }

  document.getElementById('valLine').innerHTML = d.line_online
    ? '<span class="ok-txt">在线</span>' : '<span class="err-txt">离线</span>';
  document.getElementById('valEnc').innerHTML = d.enc_online
    ? '<span class="ok-txt">在线</span>' : '<span class="err-txt">离线</span>';
  document.getElementById('valRxCmds').textContent = `回执 ${d.rx_cmds ?? 0}`;

  document.getElementById('valCp2Phase').textContent = CP2_PHASE_MAP[d.cp2_phase] || '--';
  const sTxt = SLOT_MAP[d.cp2_slot] || '未定';
  const aInfo = COLOR_MAP[d.cp2_anchor];
  document.getElementById('valSlot').innerHTML = d.cp2_slot
    ? `${sTxt} / ${aInfo ? `盯${aInfo.short}` : '-'}` : '待进入 CP2';
  const yawDeg = ((d.cp2_yaw_x10 || 0) / 10).toFixed(1);
  document.getElementById('valYawComp').textContent = `${d.cp2_yaw_x10 > 0 ? '+' : ''}${yawDeg}°`;
  document.getElementById('valAlign').textContent = `${d.align_mm ?? 0} mm | cx ${d.align_dx ?? 0} / ${d.cp2_goal_cx ?? 0}`;

  document.getElementById('valPose').textContent =
    `X ${d.mcd_x ?? 0} | Y ${d.mcd_y ?? 0} | θ ${d.mcd_th ?? 0}°`;
  document.getElementById('valArm').textContent =
    `B ${d.mcd_b ?? 0}° | L ${d.mcd_l ?? 90}° | S ${d.mcd_s ?? 0}° | G ${d.mcd_g ?? 0}`;

  /* 遥控按钮使能 */
  const canSwitch = !isMock && online && d.can_switch === 1;
  const canStart = !isMock && online && d.state === 1 && !!d.mode_selected && !d.start_armed;
  document.getElementById('btnCar1').disabled = !canSwitch;
  document.getElementById('btnCar2').disabled = !canSwitch;
  document.getElementById('btnStart').disabled = !canStart;
  document.getElementById('btnReset').disabled = isMock || !online;
  document.getElementById('btnEstop').disabled = isMock;
}

/* ======================== 事件绑定 ======================== */
function switchDataSource(mode) {
  dataSource = mode;
  document.getElementById('btnModeMock').classList.toggle('active', mode === 'mock');
  document.getElementById('btnModeEsp').classList.toggle('active', mode === 'esp');
  document.getElementById('mockPanel').style.display = mode === 'mock' ? 'block' : 'none';
  document.getElementById('espPanel').style.display = mode === 'esp' ? 'block' : 'none';
  twinRig.clearTrail();

  if (mode === 'esp') {
    espClient.start((data, netOk) => {
      espNetOk = netOk;
      if (netOk && data) latestTelemetry = data;
      else latestTelemetry = { ...latestTelemetry, online: false };
    });
    showToast('已切换至实车联机模式 (20Hz)');
  } else {
    espClient.stop();
    mockSim.restart();
    arena.resetBlocks();
    showToast('已切换至离线演示模式');
  }
}

document.getElementById('btnModeMock').addEventListener('click', () => switchDataSource('mock'));
document.getElementById('btnModeEsp').addEventListener('click', () => switchDataSource('esp'));

document.querySelectorAll('.cam-btn').forEach((btn) => {
  btn.addEventListener('click', () => setCamMode(btn.dataset.cam));
});

window.addEventListener('keydown', (e) => {
  if (e.target.tagName === 'INPUT' || e.target.tagName === 'SELECT') return;
  if (e.key === '1') setCamMode('top');
  else if (e.key === '2') setCamMode('iso');
  else if (e.key === '3') setCamMode('follow');
  else if (e.key === '4') setCamMode('arm');
});

let labelsVisible = true;
document.getElementById('btnToggleLabels').addEventListener('click', (e) => {
  labelsVisible = !labelsVisible;
  arena.setLabelsVisible(labelsVisible);
  e.target.textContent = labelsVisible ? '站点标注' : '显示标注';
});

let hudCollapsed = false;
document.getElementById('btnToggleHud').addEventListener('click', () => {
  hudCollapsed = !hudCollapsed;
  document.getElementById('leftHud').classList.toggle('collapsed', hudCollapsed);
  document.getElementById('rightHud').classList.toggle('collapsed', hudCollapsed);
  document.getElementById('btnToggleHud').textContent = hudCollapsed ? '展开面板' : '折叠面板';
});

document.getElementById('btnClearTrail').addEventListener('click', () => {
  twinRig.clearTrail();
  showToast('已清除轨迹尾迹');
});

document.getElementById('btnToggleArena').addEventListener('click', () => {
  arena.root.visible = !arena.root.visible;
});

/* Mock 控制 */
document.getElementById('btnMockCar1').addEventListener('click', () => {
  mockSim.setCarMode(1);
  arena.resetBlocks();
  twinRig.clearTrail();
  document.getElementById('btnMockCar1').classList.add('active');
  document.getElementById('btnMockCar2').classList.remove('active');
});
document.getElementById('btnMockCar2').addEventListener('click', () => {
  mockSim.setCarMode(2);
  arena.resetBlocks();
  twinRig.clearTrail();
  document.getElementById('btnMockCar2').classList.add('active');
  document.getElementById('btnMockCar1').classList.remove('active');
});
document.getElementById('btnMockRestart').addEventListener('click', () => {
  mockSim.restart();
  arena.resetBlocks();
  twinRig.clearTrail();
});
document.querySelectorAll('.mock-col').forEach((btn) => {
  btn.addEventListener('click', () => {
    document.querySelectorAll('.mock-col').forEach((b) => b.classList.remove('active'));
    btn.classList.add('active');
    mockSim.setTargetColor(Number(btn.dataset.color));
    arena.resetBlocks();
    twinRig.clearTrail();
  });
});
document.querySelectorAll('.mock-spd').forEach((btn) => {
  btn.addEventListener('click', () => {
    document.querySelectorAll('.mock-spd').forEach((b) => b.classList.remove('active'));
    btn.classList.add('active');
    mockSim.setSpeedScale(Number(btn.dataset.spd));
  });
});
document.getElementById('btnMockGate').addEventListener('click', (e) => {
  const m = mockSim.cycleGateMode();
  const txt = m === 'auto' ? '闸杆：自动' : (m === 'closed' ? '闸杆：常闭' : '闸杆：常开');
  e.target.textContent = txt;
});

/* ESP32 遥控 */
document.getElementById('btnApplyEsp').addEventListener('click', () => {
  const url = document.getElementById('inpEspUrl').value.trim();
  espClient.setBaseUrl(url);
  showToast(url ? `直连地址已设为 ${url}` : '已切换为 Vite /api 代理');
});
document.getElementById('btnCar1').addEventListener('click', () => {
  espClient.setCarMode(1).then(() => showToast('已下发：切换小车 1')).catch(() => showToast('指令发送失败'));
});
document.getElementById('btnCar2').addEventListener('click', () => {
  espClient.setCarMode(2).then(() => showToast('已下发：切换小车 2')).catch(() => showToast('指令发送失败'));
});
document.getElementById('btnStart').addEventListener('click', () => {
  espClient.requestStart().then(() => showToast('已下发：确认发车 (START)')).catch(() => showToast('发车失败'));
});

let resetArmUntil = 0;
document.getElementById('btnReset').addEventListener('click', (e) => {
  const now = Date.now();
  if (now > resetArmUntil) {
    resetArmUntil = now + 4000;
    e.target.classList.add('arming');
    e.target.textContent = '再点确认复位 (4s)';
    setTimeout(() => {
      if (Date.now() >= resetArmUntil) {
        e.target.classList.remove('arming');
        e.target.textContent = '复位重启 (双击)';
      }
    }, 4100);
    return;
  }
  resetArmUntil = 0;
  e.target.classList.remove('arming');
  e.target.textContent = '复位重启 (双击)';
  espClient.requestReset().then(() => showToast('已下发复位重启 (RESET)')).catch(() => showToast('复位失败'));
});

document.getElementById('btnEstop').addEventListener('click', () => {
  espClient.requestEstop().then(() => showToast('已下发紧急急停！')).catch(() => showToast('急停发送失败'));
});

/* 模型导入与拖拽 */
document.getElementById('btnLoadAgv').addEventListener('click', () => document.getElementById('fileAgv').click());
document.getElementById('btnLoadArena').addEventListener('click', () => document.getElementById('fileArena').click());
document.getElementById('fileAgv').addEventListener('change', async (e) => {
  const file = e.target.files?.[0];
  if (!file) return;
  try {
    const obj = await loadGlbFromFile(file);
    applyCustomAgv(obj, file.name);
  } catch {
    showToast('解析小车 .glb 失败');
  }
  e.target.value = '';
});
document.getElementById('fileArena').addEventListener('change', async (e) => {
  const file = e.target.files?.[0];
  if (!file) return;
  try {
    const obj = await loadGlbFromFile(file);
    applyCustomArena(obj, file.name);
  } catch {
    showToast('解析场地 .glb 失败');
  }
  e.target.value = '';
});
document.getElementById('btnResetModels').addEventListener('click', () => {
  twinRig.restoreParametric();
  renderJointRigUI(null);
  if (customArenaObj) {
    scene.remove(customArenaObj);
    disposeObject3D(customArenaObj);
    customArenaObj = null;
  }
  arena.setDxfTracks(null);
  arena.root.visible = true;
  document.getElementById('modelTag').textContent = '参数化模型';
  showToast('已恢复默认参数化模型');
});

/* 铰链 Gizmo 开关与手动关节测试滑块 */
document.getElementById('btnToggleGizmo').addEventListener('click', (e) => {
  const next = !twinRig.showGizmos;
  twinRig.setShowGizmos(next);
  e.target.classList.toggle('active', next);
  e.target.textContent = next ? '隐藏铰链轴心 Gizmo' : '显示铰链轴心 Gizmo';
});

function setManualMode(on) {
  manualTestOn = !!on;
  const btn = document.getElementById('btnManualToggle');
  btn.classList.toggle('active', manualTestOn);
  btn.textContent = manualTestOn ? '手动测试：开' : '手动测试：关';
}

function syncManualSliders() {
  document.getElementById('sldBase').value = manualArm.base;
  document.getElementById('sldBig').value = manualArm.big;
  document.getElementById('sldSmall').value = manualArm.small;
  document.getElementById('lblManBase').textContent = `${manualArm.base}°`;
  document.getElementById('lblManBig').textContent = `${manualArm.big}°`;
  document.getElementById('lblManSmall').textContent = `${manualArm.small}°`;
  document.getElementById('btnManGripOpen').classList.toggle('active', manualArm.grip === 0);
  document.getElementById('btnManGripClose').classList.toggle('active', manualArm.grip === 1);
}

document.getElementById('btnManualToggle').addEventListener('click', () => setManualMode(!manualTestOn));
document.getElementById('btnManualHome').addEventListener('click', () => {
  manualArm.base = 0;
  manualArm.big = 90;
  manualArm.small = 0;
  manualArm.grip = 0;
  syncManualSliders();
  setManualMode(true);
  showToast('已归位标准初态 (0°, 90°, 0°, 张开)');
});
document.getElementById('sldBase').addEventListener('input', (e) => {
  manualArm.base = Number(e.target.value);
  setManualMode(true);
  syncManualSliders();
});
document.getElementById('sldBig').addEventListener('input', (e) => {
  manualArm.big = Number(e.target.value);
  setManualMode(true);
  syncManualSliders();
});
document.getElementById('sldSmall').addEventListener('input', (e) => {
  manualArm.small = Number(e.target.value);
  setManualMode(true);
  syncManualSliders();
});
document.getElementById('btnManGripOpen').addEventListener('click', () => {
  manualArm.grip = 0;
  setManualMode(true);
  syncManualSliders();
});
document.getElementById('btnManGripClose').addEventListener('click', () => {
  manualArm.grip = 1;
  setManualMode(true);
  syncManualSliders();
});

const dropOverlay = document.getElementById('dropOverlay');
window.addEventListener('dragover', (e) => {
  e.preventDefault();
  dropOverlay.classList.add('show');
});
window.addEventListener('dragleave', (e) => {
  if (e.relatedTarget === null) dropOverlay.classList.remove('show');
});
window.addEventListener('drop', async (e) => {
  e.preventDefault();
  dropOverlay.classList.remove('show');
  const file = e.dataTransfer?.files?.[0];
  if (!file || !/\.(glb|gltf|dxf)$/i.test(file.name)) {
    showToast('请拖入 .glb、.gltf 或 .dxf 文件');
    return;
  }
  try {
    if (/\.dxf$/i.test(file.name)) {
      const text = await loadDxfFromFile(file);
      const dxfGroup = buildDxfTrackGroup(text, arena.lineMat, arena.makeRibbon);
      if (dxfGroup) {
        arena.setDxfTracks(dxfGroup);
        showToast(`已加载 1:1 DXF 赛道：${file.name}`);
      } else {
        showToast('DXF 文件中未检测到有效赛道几何');
      }
      return;
    }
    const obj = await loadGlbFromFile(file);
    if (/arena|field|map|track/i.test(file.name)) {
      applyCustomArena(obj, file.name);
    } else {
      applyCustomAgv(obj, file.name);
    }
  } catch {
    showToast('模型加载失败');
  }
});

/* 自动静默探测 public/models/agv.glb、arena.dxf（优先）与 arena.glb */
async function autoProbeModels() {
  const agvGlb = await probeAndLoadGlb('/models/agv.glb');
  if (agvGlb) applyCustomAgv(agvGlb, 'agv.glb');

  const arenaDxfText = await probeAndLoadDxf('/models/arena.dxf');
  if (arenaDxfText) {
    const dxfGroup = buildDxfTrackGroup(arenaDxfText, arena.lineMat, arena.makeRibbon);
    if (dxfGroup) {
      arena.setDxfTracks(dxfGroup);
      showToast('已加载 1:1 DXF 赛道：arena.dxf');
      return;
    }
  }

  const arenaGlb = await probeAndLoadGlb('/models/arena.glb');
  if (arenaGlb) applyCustomArena(arenaGlb, 'arena.glb');
}

/* ======================== 启动与 60FPS 主渲染循环 ======================== */
syncCalibInputs();
bindCalibEvents();
switchDataSource('mock');
autoProbeModels();

window.addEventListener('resize', () => {
  camera.aspect = window.innerWidth / window.innerHeight;
  camera.updateProjectionMatrix();
  renderer.setSize(window.innerWidth, window.innerHeight);
});

let lastTime = performance.now();
let hudAccum = 0;
let fpsFrames = 0;
let fpsAccum = 0;

function animate(now) {
  requestAnimationFrame(animate);
  const dt = Math.min(0.05, (now - lastTime) * 0.001);
  lastTime = now;

  if (dataSource === 'mock' && !manualTestOn) {
    latestTelemetry = mockSim.step(dt);
  }

  twinRig.setTargetFromTelemetry(latestTelemetry);
  twinRig.update(dt, manualTestOn ? manualArm : null);

  const gateClosed =
    dataSource === 'mock'
      ? !!latestTelemetry._mockGateClosed
      : (!!latestTelemetry.gate_paused || (latestTelemetry.vl53_online && latestTelemetry.vl53_mm <= 500));
  arena.updateGate(gateClosed, dt);
  arena.updateQrColor(Number(latestTelemetry.target_color ?? 1));
  arena.updateBlocks(
    Number(latestTelemetry.car_mode ?? 1),
    Number(latestTelemetry.target_color ?? 1),
    Number(latestTelemetry.state ?? 0),
    Number((manualTestOn ? manualArm.grip : latestTelemetry.mcd_g) ?? 0) === 1,
    twinRig.getGripAnchor(),
    dt
  );

  updateCameraFollow(dt);
  controls.update();
  renderer.render(scene, camera);

  hudAccum += dt;
  if (hudAccum >= 0.05) {
    hudAccum = 0;
    renderHud(latestTelemetry);
  }

  fpsFrames++;
  fpsAccum += dt;
  if (fpsAccum >= 0.5) {
    document.getElementById('valFps').textContent = `${Math.round(fpsFrames / fpsAccum)} FPS`;
    fpsFrames = 0;
    fpsAccum = 0;
  }
}

requestAnimationFrame(animate);
