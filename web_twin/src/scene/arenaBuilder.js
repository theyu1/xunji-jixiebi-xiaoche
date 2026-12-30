import * as THREE from 'three';

/* 坐标系对齐 ESP32/src/mcd_twin.h：
 * arena (X_mm, Y_mm) -> Three.js (x = X_mm/1000, z = -Y_mm/1000)
 * 场地板严格位于 y = 0.000，50mm 黑色循迹线 y = 0.003，160mm 横杠 y = 0.0035
 */
const LINE_Y = 0.003;
const BAR_Y = 0.0035;
const LINE_W = 0.05;

function toThree(xMm, yMm, y = LINE_Y) {
  return new THREE.Vector3(xMm * 0.001, y, -yMm * 0.001);
}

/* 修正三角形绕向朝 +Y，配合 DoubleSide 与 polygonOffset 彻底杜绝背面剔除与 Z-fighting */
function makeRibbon(points, width, material) {
  if (points.length < 2) return null;
  const positions = [];
  const indices = [];
  const half = width * 0.5;
  const up = new THREE.Vector3(0, 1, 0);
  const dir = new THREE.Vector3();
  const perp = new THREE.Vector3();

  for (let i = 0; i < points.length; i++) {
    const p = points[i];
    if (i === 0) {
      dir.subVectors(points[1], p);
    } else if (i === points.length - 1) {
      dir.subVectors(p, points[i - 1]);
    } else {
      dir.subVectors(points[i + 1], points[i - 1]);
    }
    dir.y = 0;
    if (dir.lengthSq() < 1e-9) dir.set(1, 0, 0);
    dir.normalize();
    perp.crossVectors(up, dir).normalize().multiplyScalar(half);

    positions.push(p.x - perp.x, p.y, p.z - perp.z);
    positions.push(p.x + perp.x, p.y, p.z + perp.z);

    if (i < points.length - 1) {
      const base = i * 2;
      /* 逆时针绕向朝 +Y */
      indices.push(base, base + 2, base + 1);
      indices.push(base + 1, base + 2, base + 3);
    }
  }

  const geo = new THREE.BufferGeometry();
  geo.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3));
  geo.setIndex(indices);
  geo.computeVertexNormals();
  const mesh = new THREE.Mesh(geo, material);
  mesh.receiveShadow = true;
  return mesh;
}

function addArcPoints(out, cx, cy, r, aStart, aEnd, segs = 22) {
  for (let i = 0; i <= segs; i++) {
    const t = i / segs;
    const a = aStart + (aEnd - aStart) * t;
    out.push(toThree(cx + r * Math.cos(a), cy + r * Math.sin(a)));
  }
}

function makeCrossbar(xMm, yMm, rotDeg, mat) {
  const geo = new THREE.BoxGeometry(0.05, 0.002, 0.16);
  const mesh = new THREE.Mesh(geo, mat);
  mesh.position.copy(toThree(xMm, yMm, BAR_Y));
  mesh.rotation.y = (rotDeg * Math.PI) / 180;
  mesh.receiveShadow = true;
  return mesh;
}

/* 实景黑色三面开口 U 型线框（0.46m × 0.38m，线宽 0.03m），openDir: '+x' | '-x'
 * 起点框开口朝 -x（框底竖杠在 +w/2=230mm，与循迹黑线外缘齐平，框内纯白无黑线）；
 * 终点框开口朝 +x（框底竖杠在 -w/2=5570mm，与循迹黑线外缘齐平，框内纯白无黑线）。
 */
function makeUFrame(xMm, yMm, openDir, mat) {
  const g = new THREE.Group();
  const w = 0.46;
  const h = 0.38;
  const t = 0.03;
  const topBar = new THREE.Mesh(new THREE.BoxGeometry(w, 0.002, t), mat);
  topBar.position.set(0, BAR_Y, -h / 2);
  const botBar = new THREE.Mesh(new THREE.BoxGeometry(w, 0.002, t), mat);
  botBar.position.set(0, BAR_Y, h / 2);
  const backBar = new THREE.Mesh(new THREE.BoxGeometry(t, 0.002, h + t), mat);
  backBar.position.set(openDir === '+x' ? -w / 2 : w / 2, BAR_Y, 0);
  g.add(topBar, botBar, backBar);
  g.position.copy(toThree(xMm, yMm, 0));
  return g;
}

/* 清爽贴地浅灰小字标注（精简尺寸防重叠与裁切） */
function makeSubtleLabel(text, xMm, yMm) {
  const canvas = document.createElement('canvas');
  canvas.width = 256;
  canvas.height = 64;
  const ctx = canvas.getContext('2d');
  ctx.clearRect(0, 0, 256, 64);
  ctx.fillStyle = 'rgba(51, 65, 85, 0.82)';
  ctx.font = '600 28px "Microsoft YaHei", sans-serif';
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  ctx.fillText(text, 128, 32);

  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  const mat = new THREE.MeshBasicMaterial({
    map: tex,
    transparent: true,
    depthWrite: false,
    polygonOffset: true,
    polygonOffsetFactor: -3,
    polygonOffsetUnits: -3,
  });
  const plane = new THREE.Mesh(new THREE.PlaneGeometry(0.36, 0.09), mat);
  plane.rotation.x = -Math.PI / 2;
  plane.position.copy(toThree(xMm, yMm, 0.005));
  return plane;
}

/* 纯白色中空门型矮桌（#f3f5f8，顶板 + 左右立板，下方完全中空，高约 0.30m） */
function makeWhiteHollowTable(wX, lenZ, height = 0.30) {
  const g = new THREE.Group();
  const whiteMat = new THREE.MeshStandardMaterial({
    color: 0xf3f5f8,
    roughness: 0.36,
    metalness: 0.04,
  });
  const thick = 0.018;

  const top = new THREE.Mesh(new THREE.BoxGeometry(wX, thick, lenZ), whiteMat);
  top.position.y = height - thick / 2;
  top.castShadow = true;
  top.receiveShadow = true;

  const legH = height - thick;
  const leg1 = new THREE.Mesh(new THREE.BoxGeometry(wX, legH, thick), whiteMat);
  leg1.position.set(0, legH / 2, -lenZ / 2 + thick / 2);
  leg1.castShadow = true;
  leg1.receiveShadow = true;

  const leg2 = new THREE.Mesh(new THREE.BoxGeometry(wX, legH, thick), whiteMat);
  leg2.position.set(0, legH / 2, lenZ / 2 - thick / 2);
  leg2.castShadow = true;
  leg2.receiveShadow = true;

  g.add(top, leg1, leg2);
  return g;
}

/* 通道① 实景跨线双立柱银色铝型材门架 + 侧置短立柱电机翻转白色挡板
 * - 长底脚沿 X 方向，前侧为高门架（净高 0.53m >= 0.52m，双侧圆柱对射光电传感器 + 状态灯）
 * - 后侧为双短立柱（高 0.26m），单侧装步进电机驱动白色长方形挡板绕 X 轴上下翻转：
 *   关闭时横放挡住通道，放行时向上竖起微外倾（与实拍图一致）。
 */
function makeCorridorGateGantry(spanZ = 0.58, height = 0.56) {
  const g = new THREE.Group();
  const aluMat = new THREE.MeshStandardMaterial({
    color: 0xd1d9e4,
    metalness: 0.76,
    roughness: 0.26,
  });
  const darkMat = new THREE.MeshStandardMaterial({
    color: 0x1e293b,
    roughness: 0.55,
    metalness: 0.3,
  });
  const panelMat = new THREE.MeshStandardMaterial({
    color: 0xf1f5f9,
    roughness: 0.38,
    metalness: 0.04,
  });
  const blueBatMat = new THREE.MeshStandardMaterial({
    color: 0x2563eb,
    roughness: 0.45,
  });
  const prof = 0.024;
  const footLenX = 0.24;
  const shortX = 0.10; /* 短立柱与白色翻转挡板位于高门架后方（+X / CP3.5 侧） */
  const shortH = 0.26;

  /* 左右两侧长铝型材底脚（沿 X 方向） */
  for (const side of [-1, 1]) {
    const zPos = side * (spanZ / 2);
    const foot = new THREE.Mesh(new THREE.BoxGeometry(footLenX, prof, prof), aluMat);
    foot.position.set(shortX * 0.4, prof / 2, zPos);
    foot.receiveShadow = true;
    g.add(foot);

    /* 前侧高立柱（迎向 CP3 来车方向） */
    const col = new THREE.Mesh(new THREE.BoxGeometry(prof, height, prof), aluMat);
    col.position.set(0, height / 2, zPos);
    col.castShadow = true;
    g.add(col);

    /* 后侧短立柱（位于高门架后方 +X 侧） */
    const shortCol = new THREE.Mesh(new THREE.BoxGeometry(prof, shortH, prof), aluMat);
    shortCol.position.set(shortX, shortH / 2, zPos);
    shortCol.castShadow = true;
    g.add(shortCol);

    /* 圆柱形对射光电传感器（装于高立柱上段内侧，相对对射） */
    const sensorBracket = new THREE.Mesh(new THREE.BoxGeometry(0.032, 0.036, 0.024), aluMat);
    sensorBracket.position.set(0, height - 0.10, zPos - side * (prof / 2 + 0.012));
    const sensorBody = new THREE.Mesh(new THREE.CylinderGeometry(0.009, 0.009, 0.042, 12), darkMat);
    sensorBody.rotation.x = Math.PI / 2;
    sensorBody.position.set(0, height - 0.10, zPos - side * (prof / 2 + 0.022));
    g.add(sensorBracket, sensorBody);
  }

  /* 顶部铝型材横梁（底缘净高 height - prof = 0.536m >= 0.52m） */
  const beam = new THREE.Mesh(new THREE.BoxGeometry(prof, prof, spanZ + prof), aluMat);
  beam.position.set(0, height - prof / 2, 0);
  beam.castShadow = true;
  g.add(beam);

  /* 电机侧底脚旁的驱动控制盒与蓝色电池细节 */
  const motorBox = new THREE.Mesh(new THREE.BoxGeometry(0.042, 0.042, 0.042), darkMat);
  motorBox.position.set(shortX + 0.026, 0.14, -spanZ / 2 + 0.02);
  const batPack = new THREE.Mesh(new THREE.BoxGeometry(0.07, 0.022, 0.045), blueBatMat);
  batPack.position.set(shortX + 0.05, 0.011, -spanZ / 2 - 0.045);
  g.add(motorBox, batPack);

  /* 顶部光电状态指示灯（停等红灯 / 放行绿灯） */
  const lampBase = new THREE.Mesh(new THREE.CylinderGeometry(0.015, 0.018, 0.018, 16), darkMat);
  lampBase.position.set(0, height + 0.009, -spanZ / 2);
  const lampMat = new THREE.MeshStandardMaterial({
    color: 0x10b981,
    emissive: 0x10b981,
    emissiveIntensity: 0.95,
  });
  const lamp = new THREE.Mesh(new THREE.SphereGeometry(0.02, 16, 16), lampMat);
  lamp.position.set(0, height + 0.028, -spanZ / 2);
  g.add(lampBase, lamp);

  /* 联动翻转白色挡板（位于高门架后方 +X 侧，绕 X 轴上下翻转：0 = 横挡通道，-100° = 竖起微外倾放行） */
  const gatePivot = new THREE.Group();
  gatePivot.position.set(shortX + 0.026, 0.14, -spanZ / 2 + 0.02);

  const armBar = new THREE.Mesh(new THREE.BoxGeometry(0.016, 0.024, 0.24), panelMat);
  armBar.position.set(0, 0, 0.12);
  const boardLenZ = spanZ - 0.06;
  const gateBoard = new THREE.Mesh(new THREE.BoxGeometry(0.008, 0.19, boardLenZ), panelMat);
  gateBoard.position.set(0.012, 0.02, boardLenZ / 2 + 0.02);
  gateBoard.castShadow = true;
  gateBoard.receiveShadow = true;

  gatePivot.add(armBar, gateBoard);
  g.add(gatePivot);
  return { group: g, gatePivot, lampMat };
}

/* 银色铝型材跨线限高门架（通道③，立柱高 0.55m，横梁净空 >= 0.52m） */
function makeAluminumGantry(spanZ, height = 0.55) {
  const g = new THREE.Group();
  const aluMat = new THREE.MeshStandardMaterial({
    color: 0xcbd5e1,
    metalness: 0.72,
    roughness: 0.32,
  });
  const darkMat = new THREE.MeshStandardMaterial({ color: 0x1e293b, roughness: 0.6 });
  const prof = 0.03;

  const colL = new THREE.Mesh(new THREE.BoxGeometry(prof, height, prof), aluMat);
  colL.position.set(0, height / 2, -spanZ / 2);
  colL.castShadow = true;

  const colR = new THREE.Mesh(new THREE.BoxGeometry(prof, height, prof), aluMat);
  colR.position.set(0, height / 2, spanZ / 2);
  colR.castShadow = true;

  const footL = new THREE.Mesh(new THREE.BoxGeometry(0.10, 0.012, 0.08), darkMat);
  footL.position.set(0, 0.006, -spanZ / 2);
  const footR = new THREE.Mesh(new THREE.BoxGeometry(0.10, 0.012, 0.08), darkMat);
  footR.position.set(0, 0.006, spanZ / 2);

  const beam = new THREE.Mesh(new THREE.BoxGeometry(prof, prof, spanZ + prof), aluMat);
  beam.position.set(0, height - prof / 2, 0);
  beam.castShadow = true;

  g.add(colL, colR, footL, footR, beam);
  return { group: g };
}

/* CP1 二维码扫码立架与动态颜色屏幕 */
function makeQrStand(xMm, yMm, faceRotY) {
  const g = new THREE.Group();
  const aluMat = new THREE.MeshStandardMaterial({ color: 0x94a3b8, metalness: 0.6, roughness: 0.35 });
  const bodyMat = new THREE.MeshStandardMaterial({ color: 0x1e293b, roughness: 0.5 });

  const base = new THREE.Mesh(new THREE.BoxGeometry(0.14, 0.015, 0.12), bodyMat);
  base.position.y = 0.0075;
  const pole = new THREE.Mesh(new THREE.CylinderGeometry(0.012, 0.012, 0.32, 12), aluMat);
  pole.position.y = 0.16;
  const frame = new THREE.Mesh(new THREE.BoxGeometry(0.20, 0.15, 0.016), bodyMat);
  frame.position.set(0, 0.32, 0);
  frame.castShadow = true;

  const canvas = document.createElement('canvas');
  canvas.width = 160;
  canvas.height = 120;
  const ctx = canvas.getContext('2d');
  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  const screen = new THREE.Mesh(
    new THREE.PlaneGeometry(0.17, 0.12),
    new THREE.MeshBasicMaterial({ map: tex })
  );
  screen.position.set(0, 0.32, 0.009);

  g.add(base, pole, frame, screen);
  g.position.copy(toThree(xMm, yMm, 0));
  g.rotation.y = faceRotY;

  let lastColor = -1;
  function setColor(colorId) {
    if (colorId === lastColor) return;
    lastColor = colorId;
    const bgMap = { 1: '#ef4444', 2: '#10b981', 3: '#2563eb' };
    const txtMap = { 1: 'RED', 2: 'GREEN', 3: 'BLUE' };
    ctx.fillStyle = bgMap[colorId] || '#334155';
    ctx.fillRect(0, 0, 160, 120);
    /* 简易 QR 码图案 */
    ctx.fillStyle = '#ffffff';
    ctx.fillRect(14, 14, 62, 62);
    ctx.fillStyle = '#0f172a';
    for (let r = 0; r < 5; r++) {
      for (let c = 0; c < 5; c++) {
        if ((r + c) % 2 === 0 || (r === 0 && c === 0) || (r === 4 && c === 4)) {
          ctx.fillRect(20 + c * 10, 20 + r * 10, 8, 8);
        }
      }
    }
    ctx.fillStyle = '#ffffff';
    ctx.font = 'bold 22px sans-serif';
    ctx.textAlign = 'center';
    ctx.fillText(txtMap[colorId] || 'QR', 118, 56);
    ctx.font = 'bold 14px sans-serif';
    ctx.fillText('CP1 SCAN', 80, 102);
    tex.needsUpdate = true;
  }

  setColor(1);
  return { group: g, setColor };
}

export function buildArena() {
  const root = new THREE.Group();
  root.name = 'DefaultArena';

  /* 1. 7500 × 4500 mm 哑光浅灰白工业地板（顶面严格 y = 0.000） */
  const floorGeo = new THREE.PlaneGeometry(7.5, 4.5);
  const floorMat = new THREE.MeshStandardMaterial({
    color: 0xe6ebf0,
    roughness: 0.88,
    metalness: 0.02,
  });
  const floor = new THREE.Mesh(floorGeo, floorMat);
  floor.rotation.x = -Math.PI / 2;
  floor.position.set(2.9, 0.0, 0);
  floor.receiveShadow = true;
  root.add(floor);

  const subFloor = new THREE.Mesh(
    new THREE.BoxGeometry(7.66, 0.06, 4.66),
    new THREE.MeshStandardMaterial({ color: 0x1e293b, roughness: 0.75 })
  );
  subFloor.position.set(2.9, -0.031, 0);
  root.add(subFloor);

  const grid = new THREE.GridHelper(7.5, 30, 0xb8c4d4, 0xd4dde8);
  grid.position.set(2.9, 0.0008, 0);
  grid.scale.set(1, 1, 4.5 / 7.5);
  grid.material.opacity = 0.35;
  grid.material.transparent = true;
  root.add(grid);

  /* 50mm 纯深黑哑光循迹线材质（DoubleSide + polygonOffset 杜绝闪烁与剔除） */
  const lineMat = new THREE.MeshStandardMaterial({
    color: 0x1a1d24,
    roughness: 0.92,
    metalness: 0.02,
    side: THREE.DoubleSide,
    polygonOffset: true,
    polygonOffsetFactor: -2,
    polygonOffsetUnits: -2,
  });

  /* 参数化赛道总组（若存在 public/models/arena.dxf，则优先切换为 1:1 DXF 赛道） */
  const parametricTracks = new THREE.Group();
  parametricTracks.name = 'ParametricTracks';
  root.add(parametricTracks);

  /* 2. 主赛道（通道①）小车 1（上方）与小车 2（下方镜像） */
  for (const sign of [1, -1]) {
    const yTop = 1400 * sign;
    const yArc1 = 1100 * sign;
    const yArc2 = 300 * sign;

    /* 黑线严格止于起点 U 型框口外缘 (x=230mm) 与终点 U 型框口外缘 (x=5570mm)，框内地面纯白干净 */
    const ptsL = [];
    ptsL.push(toThree(230, yTop));
    ptsL.push(toThree(750, yTop));
    if (sign > 0) {
      addArcPoints(ptsL, 750, yArc1, 300, Math.PI / 2, 0, 18);
      ptsL.push(toThree(1050, 300));
      addArcPoints(ptsL, 1350, yArc2, 300, Math.PI, Math.PI * 1.5, 18);
    } else {
      addArcPoints(ptsL, 750, yArc1, 300, -Math.PI / 2, 0, 18);
      ptsL.push(toThree(1050, -300));
      addArcPoints(ptsL, 1350, yArc2, 300, Math.PI, Math.PI / 2, 18);
    }
    ptsL.push(toThree(1600, 0));
    parametricTracks.add(makeRibbon(ptsL, LINE_W, lineMat));

    const ptsR = [];
    ptsR.push(toThree(4200, 0));
    ptsR.push(toThree(4450, 0));
    if (sign > 0) {
      addArcPoints(ptsR, 4450, yArc2, 300, -Math.PI / 2, 0, 18);
      ptsR.push(toThree(4750, 1100));
      addArcPoints(ptsR, 5050, yArc1, 300, Math.PI, Math.PI / 2, 18);
    } else {
      addArcPoints(ptsR, 4450, yArc2, 300, Math.PI / 2, 0, 18);
      ptsR.push(toThree(4750, -1100));
      addArcPoints(ptsR, 5050, yArc1, 300, Math.PI, Math.PI * 1.5, 18);
    }
    ptsR.push(toThree(5570, yTop));
    parametricTracks.add(makeRibbon(ptsR, LINE_W, lineMat));

    /* 实景黑色三面开口 U 型起点框 (x=0，开口朝-x) & 终点停车框 (x=5800，开口朝+x) */
    parametricTracks.add(makeUFrame(0, yTop, '-x', lineMat));
    parametricTracks.add(makeUFrame(5800, yTop, '+x', lineMat));

    /* 检查点横杠 (160mm) */
    parametricTracks.add(makeCrossbar(500, yTop, 0, lineMat));          /* CP1 */
    parametricTracks.add(makeCrossbar(1050, 560 * sign, 90, lineMat));  /* CP2 */
    parametricTracks.add(makeCrossbar(4750, 560 * sign, 90, lineMat));  /* CP4 */
  }

  /* 通道① 中间直道 (2600mm) + CP3 / CP3.5 横杠 */
  parametricTracks.add(makeRibbon([toThree(1350, 0), toThree(4450, 0)], LINE_W, lineMat));
  parametricTracks.add(makeCrossbar(1600, 0, 0, lineMat));
  parametricTracks.add(makeCrossbar(4200, 0, 0, lineMat));

  /* 3. 通道③（上方 8 字水滴形限高环道，严格对齐工程图 DXF 1:1 几何）
   *    入口 R=300 向上 -> (1900,500) -> R=300 向右 -> (2390,800)
   *    -> R=1200 内切过渡弧(中心 2390,2000) -> 顶部 R=450 圆环(中心 2900,1450)
   *    -> R=1200 内切过渡弧(中心 3410,2000) -> (3600,800) -> R=300 向下 -> (3900,300) -> R=300 汇入 CP3.5
   */
  const tangDeg = (Math.atan2(550, 510) * 180) / Math.PI; /* ~47.16° */
  const aJoinR = ((360 - tangDeg) * Math.PI) / 180;       /* ~312.84° */
  const aJoinL = ((180 + tangDeg) * Math.PI) / 180;       /* ~227.16° */

  const ch3 = [];
  addArcPoints(ch3, 1600, 300, 300, Math.PI * 1.5, Math.PI * 2, 18);
  ch3.push(toThree(1900, 500));
  addArcPoints(ch3, 2200, 500, 300, Math.PI, Math.PI * 0.5, 18);
  ch3.push(toThree(2390, 800));
  addArcPoints(ch3, 2390, 2000, 1200, Math.PI * 1.5, aJoinR, 24);
  /* 顶部 R=450 环：从 312.84° 逆时针经 360°/90°/180° 至 227.16°（+2π 保证逆时针完整绕顶） */
  addArcPoints(ch3, 2900, 1450, 450, aJoinR, aJoinL + Math.PI * 2, 44);
  addArcPoints(ch3, 3410, 2000, 1200, aJoinL, Math.PI * 1.5, 24);
  ch3.push(toThree(3600, 800));
  addArcPoints(ch3, 3600, 500, 300, Math.PI * 0.5, 0, 18);
  ch3.push(toThree(3900, 300));
  addArcPoints(ch3, 4200, 300, 300, Math.PI, Math.PI * 1.5, 18);
  parametricTracks.add(makeRibbon(ch3, LINE_W, lineMat));

  /* 4. 通道②（下方连续 S 弯 + 两个 R=350 外切干扰圆，严格对齐工程图 DXF 1:1 几何）
   *    入口 R=300 向下 -> (1900,-875) -> 左谷 R=350(2250,-875) -> 中峰 R=300(2900,-875)
   *    -> 右谷 R=350(3550,-875) -> (3900,-300) -> R=300 汇入 CP3.5
   */
  const ch2 = [];
  addArcPoints(ch2, 1600, -300, 300, Math.PI * 0.5, 0, 18);
  ch2.push(toThree(1900, -875));
  addArcPoints(ch2, 2250, -875, 350, Math.PI, Math.PI * 2, 26);
  addArcPoints(ch2, 2900, -875, 300, Math.PI, 0, 26);
  addArcPoints(ch2, 3550, -875, 350, Math.PI, Math.PI * 2, 26);
  ch2.push(toThree(3900, -300));
  addArcPoints(ch2, 4200, -300, 300, Math.PI, Math.PI * 0.5, 18);
  parametricTracks.add(makeRibbon(ch2, LINE_W, lineMat));

  /* 两个 R=350 完整干扰圆，分别在 (2250,-1225) 与 (3550,-1225) 与 S 弯底谷外切 */
  for (const cx of [2250, 3550]) {
    const circlePts = [];
    addArcPoints(circlePts, cx, -1575, 350, 0, Math.PI * 2, 44);
    parametricTracks.add(makeRibbon(circlePts, LINE_W, lineMat));
  }

  /* 5. 精简贴地浅灰标注（避开料台、门架与视野边缘，杜绝重叠与裁切） */
  const labelsGroup = new THREE.Group();
  labelsGroup.name = 'ArenaLabels';
  labelsGroup.add(makeSubtleLabel('起点 1', 0, 1740));
  labelsGroup.add(makeSubtleLabel('起点 2', 0, -1740));
  labelsGroup.add(makeSubtleLabel('CP1', 500, 1180));
  labelsGroup.add(makeSubtleLabel('CP2 取料', 680, 960));
  labelsGroup.add(makeSubtleLabel('CP3', 1600, -230));
  labelsGroup.add(makeSubtleLabel('通道①', 2900, 420));
  labelsGroup.add(makeSubtleLabel('CP3.5', 4200, -230));
  labelsGroup.add(makeSubtleLabel('CP4 放料', 5120, 960));
  labelsGroup.add(makeSubtleLabel('终点 1', 5800, 1740));
  labelsGroup.add(makeSubtleLabel('终点 2', 5800, -1740));
  root.add(labelsGroup);

  /* 6. 通道① 跨线双立柱银色铝型材门架（居中于 x=2900mm, y=0，净高 0.53m >= 0.52m） */
  const corridorGate = makeCorridorGateGantry(0.58, 0.56);
  corridorGate.group.position.copy(toThree(2900, 0, 0));
  root.add(corridorGate.group);

  /* 通道③ 上方限高门架（跨于 R=450 顶部弧线 y=1900mm 处，净空 0.53m >= 0.52m 绝不擦碰机械臂） */
  const limitGantry = makeAluminumGantry(0.56, 0.56);
  limitGantry.group.position.copy(toThree(2900, 1900, 0));
  root.add(limitGantry.group);

  /* 7. CP1 二维码扫码立架（小车1 左侧 y=+1780，小车2 右侧 y=-1780） */
  const qrStand1 = makeQrStand(500, 1780, 0);
  const qrStand2 = makeQrStand(500, -1780, Math.PI);
  root.add(qrStand1.group, qrStand2.group);

  /* 8. 4 个纯白色中空门型料台（#f3f5f8，高 0.30m）+ 三色 40mm 料箱
   *    考虑机械臂底座 basePivot 相对车体中心前移 +60mm：
   *    - CP2 取料台：x=685mm, y=±500mm（车停 y=±560 朝向 ∓Y，机械臂中心严格对齐 3 个槽位 ±110/0 mm）
   *    - CP4 放料台：x=5110mm, y=±620mm（车停 y=±560 朝向 ±Y，机械臂中心严格对齐台面中心）
   */
  const blocks = [];
  const tablesMeta = [];

  for (const car of [1, 2]) {
    const sign = car === 1 ? 1 : -1;

    /* CP2 白色中空取料台 */
    const pickPos = toThree(685, 500 * sign, 0);
    const pickTable = makeWhiteHollowTable(0.26, 0.38, 0.30);
    pickTable.position.copy(pickPos);
    root.add(pickTable);
    tablesMeta.push({ cx: pickPos.x, cz: pickPos.z, hx: 0.13, hz: 0.19, topY: 0.30 });

    /* 红(1)=S1, 绿(2)=S2, 蓝(3)=S3（槽距 110mm，与小车 CP2 点动后夹爪真实世界坐标精确对齐） */
    const slotColors = [
      { id: 1, hex: 0xef4444, offY: 110 * sign },
      { id: 2, hex: 0x10b981, offY: 0 },
      { id: 3, hex: 0x2563eb, offY: -110 * sign },
    ];
    for (const sc of slotColors) {
      const box = new THREE.Mesh(
        new THREE.BoxGeometry(0.04, 0.04, 0.04),
        new THREE.MeshStandardMaterial({ color: sc.hex, roughness: 0.32, metalness: 0.08 })
      );
      const homePos = toThree(695, 500 * sign + sc.offY, 0.32);
      box.position.copy(homePos);
      box.castShadow = true;
      root.add(box);
      blocks.push({
        car,
        colorId: sc.id,
        mesh: box,
        homePos: homePos.clone(),
        state: 'free', /* 'free' | 'carried' */
        vy: 0,
      });
    }

    /* CP4 白色中空放料台（位于 +X 最外侧 x=5110mm, y=±620mm） */
    const dropPos = toThree(5110, 620 * sign, 0);
    const dropTable = makeWhiteHollowTable(0.26, 0.36, 0.30);
    dropTable.position.copy(dropPos);
    root.add(dropTable);
    tablesMeta.push({ cx: dropPos.x, cz: dropPos.z, hx: 0.13, hz: 0.18, topY: 0.30 });
  }

  let dxfTracksGroup = null;
  function setDxfTracks(dxfGroup) {
    if (dxfTracksGroup) {
      root.remove(dxfTracksGroup);
      dxfTracksGroup = null;
    }
    if (dxfGroup) {
      dxfTracksGroup = dxfGroup;
      root.add(dxfTracksGroup);
      parametricTracks.visible = false;
    } else {
      parametricTracks.visible = true;
    }
  }

  let gateFlip = -Math.PI * 0.56; /* 默认向上竖起微外倾放行（与实拍一致） */

  function updateGate(closed, dt) {
    const target = closed ? 0 : -Math.PI * 0.56;
    gateFlip += (target - gateFlip) * Math.min(1, dt * 8);
    corridorGate.gatePivot.rotation.x = gateFlip;
    const c = closed ? 0xef4444 : 0x10b981;
    corridorGate.lampMat.color.setHex(c);
    corridorGate.lampMat.emissive.setHex(c);
  }

  function updateQrColor(colorId) {
    qrStand1.setColor(colorId);
    qrStand2.setColor(colorId);
  }

  function setLabelsVisible(v) {
    labelsGroup.visible = !!v;
  }

  let carriedBlock = null;
  const _anchorWorld = new THREE.Vector3();
  const _blockWorld = new THREE.Vector3();

  function resetBlocks() {
    carriedBlock = null;
    for (const b of blocks) {
      b.state = 'free';
      b.vy = 0;
      if (b.mesh.parent !== root) {
        root.add(b.mesh);
      }
      b.mesh.position.copy(b.homePos);
      b.mesh.rotation.set(0, 0, 0);
    }
  }

  function getSupportY(x, z) {
    for (const t of tablesMeta) {
      if (Math.abs(x - t.cx) <= t.hx && Math.abs(z - t.cz) <= t.hz) {
        return t.topY + 0.02; /* 40mm 料箱半高 0.02m */
      }
    }
    return 0.02;
  }

  /**
   * 真实物理近距抓取与重力释放（无状态机瞬移吸附）：
   * - 仅当夹爪闭合且某槽位料箱真实处于两指内侧夹持包络内时，通过 attach() 原位夹起；
   * - 夹爪张开时通过 root.attach() 在当前空间原位释放，受重力平稳落到下方台面或地面。
   */
  function updateBlocks(carMode, targetColor, st, gripClosed, gripAnchor, dt = 0.016) {
    if (st === 0 || st === 1) {
      resetBlocks();
      return;
    }

    if (gripClosed && !carriedBlock && gripAnchor) {
      gripAnchor.getWorldPosition(_anchorWorld);
      let best = null;
      let bestDist = Infinity;
      for (const b of blocks) {
        if (b.state !== 'free') continue;
        b.mesh.getWorldPosition(_blockWorld);
        const dx = _blockWorld.x - _anchorWorld.x;
        const dy = _blockWorld.y - _anchorWorld.y;
        const dz = _blockWorld.z - _anchorWorld.z;
        const distXZ = Math.hypot(dx, dz);
        /* 仅当料箱真实位于两指夹持区间内（水平 <= 48mm, 竖直 <= 45mm）才夹紧 */
        if (distXZ <= 0.048 && Math.abs(dy) <= 0.045) {
          const d = Math.hypot(distXZ, dy);
          if (d < bestDist) {
            bestDist = d;
            best = b;
          }
        }
      }
      if (best) {
        carriedBlock = best;
        best.state = 'carried';
        best.vy = 0;
        /* 使用 attach() 保持世界坐标零瞬移，再随两指合拢轻微居中到夹持面 */
        gripAnchor.attach(best.mesh);
      }
    } else if (!gripClosed && carriedBlock) {
      const b = carriedBlock;
      carriedBlock = null;
      b.state = 'free';
      b.vy = 0;
      /* 原位释放，绝不瞬移到预设点 */
      root.attach(b.mesh);
    }

    /* 夹持中：两指闭合力使料箱在局部 Z 方向轻微自定心并保持竖直 */
    if (carriedBlock) {
      const k = Math.min(1, dt * 16);
      carriedBlock.mesh.position.z += (0 - carriedBlock.mesh.position.z) * k;
      carriedBlock.mesh.rotation.x += (0 - carriedBlock.mesh.rotation.x) * k;
      carriedBlock.mesh.rotation.z += (0 - carriedBlock.mesh.rotation.z) * k;
    }

    /* 自由状态料箱受重力平稳落到台面或地面 */
    for (const b of blocks) {
      if (b.state !== 'free') continue;
      const floorY = getSupportY(b.mesh.position.x, b.mesh.position.z);
      if (b.mesh.position.y > floorY + 0.0005) {
        b.vy -= 9.8 * dt;
        b.mesh.position.y += b.vy * dt;
        if (b.mesh.position.y <= floorY) {
          b.mesh.position.y = floorY;
          b.vy = 0;
        }
      } else if (b.mesh.position.y < floorY - 0.0005) {
        b.mesh.position.y = floorY;
        b.vy = 0;
      }
      b.mesh.rotation.x = 0;
      b.mesh.rotation.z = 0;
    }
  }

  return {
    root,
    lineMat,
    makeRibbon,
    setDxfTracks,
    updateGate,
    updateQrColor,
    setLabelsVisible,
    updateBlocks,
    resetBlocks,
  };
}
