import * as THREE from 'three';

/* 坐标系对齐 ESP32/src/mcd_twin.h：
 * arena (X_mm, Y_mm) -> Three.js (x = X_mm/1000, z = -Y_mm/1000)
 */
const LINE_Y = 0.0025;
const LINE_W = 0.05;

function toThree(xMm, yMm, y = LINE_Y) {
  return new THREE.Vector3(xMm * 0.001, y, -yMm * 0.001);
}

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
      indices.push(base, base + 1, base + 2);
      indices.push(base + 1, base + 3, base + 2);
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

function addArcPoints(out, cx, cy, r, aStart, aEnd, segs = 20) {
  for (let i = 0; i <= segs; i++) {
    const t = i / segs;
    const a = aStart + (aEnd - aStart) * t;
    out.push(toThree(cx + r * Math.cos(a), cy + r * Math.sin(a)));
  }
}

function makeCrossbar(xMm, yMm, rotDeg, mat) {
  const geo = new THREE.BoxGeometry(0.05, 0.004, 0.16);
  const mesh = new THREE.Mesh(geo, mat);
  mesh.position.copy(toThree(xMm, yMm, 0.002));
  mesh.rotation.y = (rotDeg * Math.PI) / 180;
  mesh.receiveShadow = true;
  return mesh;
}

function makeZoneBox(xMm, yMm, wMm, hMm, colorHex) {
  const group = new THREE.Group();
  const mat = new THREE.MeshStandardMaterial({ color: colorHex, roughness: 0.7 });
  const w = wMm * 0.001;
  const h = hMm * 0.001;
  const t = 0.035;
  const bars = [
    [w, t, 0, -h / 2],
    [w, t, 0, h / 2],
    [t, h, -w / 2, 0],
    [t, h, w / 2, 0],
  ];
  for (const [bw, bh, ox, oz] of bars) {
    const m = new THREE.Mesh(new THREE.BoxGeometry(bw, 0.004, bh), mat);
    m.position.set(ox, 0.002, oz);
    group.add(m);
  }
  group.position.copy(toThree(xMm, yMm, 0));
  return group;
}

function makeFloorLabel(text, xMm, yMm, color = '#334155') {
  const canvas = document.createElement('canvas');
  canvas.width = 256;
  canvas.height = 96;
  const ctx = canvas.getContext('2d');
  ctx.fillStyle = 'rgba(15, 23, 42, 0.78)';
  ctx.roundRect(8, 12, 240, 72, 14);
  ctx.fill();
  ctx.strokeStyle = color;
  ctx.lineWidth = 4;
  ctx.stroke();
  ctx.fillStyle = '#f8fafc';
  ctx.font = 'bold 34px "Microsoft YaHei", sans-serif';
  ctx.textAlign = 'center';
  ctx.textBaseline = 'middle';
  ctx.fillText(text, 128, 48);

  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  const mat = new THREE.MeshBasicMaterial({ map: tex, transparent: true });
  const plane = new THREE.Mesh(new THREE.PlaneGeometry(0.42, 0.16), mat);
  plane.rotation.x = -Math.PI / 2;
  plane.position.copy(toThree(xMm, yMm, 0.004));
  return plane;
}

export function buildArena() {
  const root = new THREE.Group();
  root.name = 'DefaultArena';

  /* 1. 7500 × 4500 mm 工业浅灰地板（X: -0.85..6.65m, Z: -2.25..2.25m） */
  const floorGeo = new THREE.PlaneGeometry(7.5, 4.5);
  const floorMat = new THREE.MeshStandardMaterial({
    color: 0xdbe3ec,
    roughness: 0.85,
    metalness: 0.05,
  });
  const floor = new THREE.Mesh(floorGeo, floorMat);
  floor.rotation.x = -Math.PI / 2;
  floor.position.set(2.9, 0, 0);
  floor.receiveShadow = true;
  root.add(floor);

  /* 外围深色底座与科技网格 */
  const subFloor = new THREE.Mesh(
    new THREE.BoxGeometry(7.7, 0.06, 4.7),
    new THREE.MeshStandardMaterial({ color: 0x1e293b, roughness: 0.7 })
  );
  subFloor.position.set(2.9, -0.032, 0);
  root.add(subFloor);

  const grid = new THREE.GridHelper(7.5, 30, 0x94a3b8, 0xcbd5e1);
  grid.position.set(2.9, 0.001, 0);
  grid.scale.set(1, 1, 4.5 / 7.5);
  grid.material.opacity = 0.45;
  grid.material.transparent = true;
  root.add(grid);

  const lineMat = new THREE.MeshStandardMaterial({ color: 0x111827, roughness: 0.9 });
  const decLineMat = new THREE.MeshStandardMaterial({ color: 0x334155, roughness: 0.9 });

  /* 2. 主赛道（通道①）小车 1（上方）与小车 2（下方镜像） */
  for (const sign of [1, -1]) {
    const pts = [];
    const yTop = 1400 * sign;
    const yArc1 = 1100 * sign;
    const yArc2 = 300 * sign;
    pts.push(toThree(0, yTop));
    pts.push(toThree(750, yTop));
    if (sign > 0) {
      addArcPoints(pts, 750, yArc1, 300, Math.PI / 2, 0, 16);
      pts.push(toThree(1050, 300));
      addArcPoints(pts, 1350, yArc2, 300, Math.PI, Math.PI * 1.5, 16);
    } else {
      addArcPoints(pts, 750, yArc1, 300, -Math.PI / 2, 0, 16);
      pts.push(toThree(1050, -300));
      addArcPoints(pts, 1350, yArc2, 300, Math.PI, Math.PI / 2, 16);
    }
    pts.push(toThree(1600, 0));
    const ribbonL = makeRibbon(pts, LINE_W, lineMat);
    if (ribbonL) root.add(ribbonL);

    const ptsR = [];
    ptsR.push(toThree(4200, 0));
    ptsR.push(toThree(4450, 0));
    if (sign > 0) {
      addArcPoints(ptsR, 4450, yArc2, 300, -Math.PI / 2, 0, 16);
      ptsR.push(toThree(4750, 1100));
      addArcPoints(ptsR, 5050, yArc1, 300, Math.PI, Math.PI / 2, 16);
    } else {
      addArcPoints(ptsR, 4450, yArc2, 300, Math.PI / 2, 0, 16);
      ptsR.push(toThree(4750, -1100));
      addArcPoints(ptsR, 5050, yArc1, 300, Math.PI, Math.PI * 1.5, 16);
    }
    ptsR.push(toThree(5800, yTop));
    const ribbonR = makeRibbon(ptsR, LINE_W, lineMat);
    if (ribbonR) root.add(ribbonR);

    /* 起点框、终点框、检查点横杠 */
    root.add(makeZoneBox(0, yTop, 380, 380, sign > 0 ? 0x2563eb : 0x059669));
    root.add(makeZoneBox(5800, yTop, 380, 380, 0x475569));
    root.add(makeCrossbar(500, yTop, 0, lineMat));          /* CP1 */
    root.add(makeCrossbar(1050, 560 * sign, 90, lineMat));  /* CP2 */
    root.add(makeCrossbar(4750, 560 * sign, 90, lineMat));  /* CP4 */
  }

  /* 通道① 中间直道 (2600mm) + CP3 / CP3.5 横杠 */
  root.add(makeRibbon([toThree(1350, 0), toThree(4450, 0)], LINE_W, lineMat));
  root.add(makeCrossbar(1600, 0, 0, lineMat));
  root.add(makeCrossbar(4200, 0, 0, lineMat));

  /* 3. 装饰性参照线：通道③上方环形线 (R=450mm) 与通道②下方 S 弯 (R=350/300/350mm) */
  const ch3 = [];
  ch3.push(toThree(1600, 0));
  addArcPoints(ch3, 2100, 450, 450, Math.PI, Math.PI * 0.5, 18);
  ch3.push(toThree(3700, 900));
  addArcPoints(ch3, 3700, 450, 450, Math.PI * 0.5, 0, 18);
  ch3.push(toThree(4200, 0));
  const ch3Mesh = makeRibbon(ch3, 0.04, decLineMat);
  if (ch3Mesh) root.add(ch3Mesh);

  const ch2 = [];
  ch2.push(toThree(1600, 0));
  addArcPoints(ch2, 2100, -350, 350, Math.PI, Math.PI * 1.5, 16);
  addArcPoints(ch2, 2600, -1000, 300, Math.PI * 0.5, -Math.PI * 0.5, 18);
  addArcPoints(ch2, 3200, -700, 300, Math.PI * 1.5, Math.PI * 0.5, 18);
  addArcPoints(ch2, 3700, -350, 350, -Math.PI * 0.5, 0, 16);
  ch2.push(toThree(4200, 0));
  const ch2Mesh = makeRibbon(ch2, 0.04, decLineMat);
  if (ch2Mesh) root.add(ch2Mesh);

  /* 干扰圆（通道②两侧） */
  for (const cx of [2500, 3300]) {
    const circlePts = [];
    addArcPoints(circlePts, cx, -1520, 180, 0, Math.PI * 2, 24);
    const cm = makeRibbon(circlePts, 0.03, decLineMat);
    if (cm) root.add(cm);
  }

  /* 4. 场地标识文字 */
  root.add(makeFloorLabel('起点1', 0, 1740, '#3b82f6'));
  root.add(makeFloorLabel('起点2', 0, -1740, '#10b981'));
  root.add(makeFloorLabel('CP1 扫码', 500, 1740, '#0ea5e9'));
  root.add(makeFloorLabel('CP2 取料', 1420, 560, '#f59e0b'));
  root.add(makeFloorLabel('CP3', 1600, -240, '#64748b'));
  root.add(makeFloorLabel('通道① 2600mm', 2900, 260, '#38bdf8'));
  root.add(makeFloorLabel('CP3.5', 4200, -240, '#64748b'));
  root.add(makeFloorLabel('CP4 放料', 4380, 560, '#10b981'));
  root.add(makeFloorLabel('停车位1', 5800, 1740, '#3b82f6'));
  root.add(makeFloorLabel('停车位2', 5800, -1740, '#10b981'));

  /* 5. 通道① 电动闸杆（位于中间直道 x=2900mm 处） */
  const gateGroup = new THREE.Group();
  gateGroup.position.copy(toThree(2900, 260, 0));

  const post = new THREE.Mesh(
    new THREE.BoxGeometry(0.08, 0.34, 0.08),
    new THREE.MeshStandardMaterial({ color: 0x334155, metalness: 0.4, roughness: 0.5 })
  );
  post.position.y = 0.17;
  post.castShadow = true;
  gateGroup.add(post);

  const lampMat = new THREE.MeshStandardMaterial({
    color: 0x10b981,
    emissive: 0x10b981,
    emissiveIntensity: 0.8,
  });
  const lamp = new THREE.Mesh(new THREE.SphereGeometry(0.032, 16, 16), lampMat);
  lamp.position.y = 0.36;
  gateGroup.add(lamp);

  const gatePivot = new THREE.Group();
  gatePivot.position.set(0, 0.28, 0.04);
  const armBar = new THREE.Mesh(
    new THREE.BoxGeometry(0.032, 0.032, 0.56),
    new THREE.MeshStandardMaterial({ color: 0xf59e0b, roughness: 0.4 })
  );
  armBar.position.set(0, 0, 0.28);
  armBar.castShadow = true;
  gatePivot.add(armBar);
  gateGroup.add(gatePivot);
  root.add(gateGroup);

  /* 6. CP2 取料台 & CP4 放料台（高度 0.30m） + 三色料箱 (40×40×40mm) */
  const tableMat = new THREE.MeshStandardMaterial({ color: 0x475569, roughness: 0.6, metalness: 0.2 });
  const topMat = new THREE.MeshStandardMaterial({ color: 0xe2e8f0, roughness: 0.5 });

  const blocks = [];
  const dropTargets = {
    1: toThree(4370, 560, 0.32),
    2: toThree(4370, -560, 0.32),
  };

  for (const car of [1, 2]) {
    const sign = car === 1 ? 1 : -1;
    /* 取料台位于 CP2 内侧（小车1 朝 -Y 抓右侧 -> x=670mm；小车2 朝 +Y 抓左侧 -> x=670mm） */
    const pickTableX = 670;
    const pickTableY = 560 * sign;
    const pickTable = new THREE.Group();
    const leg = new THREE.Mesh(new THREE.BoxGeometry(0.24, 0.28, 0.38), tableMat);
    leg.position.y = 0.14;
    leg.castShadow = true;
    const top = new THREE.Mesh(new THREE.BoxGeometry(0.26, 0.02, 0.40), topMat);
    top.position.y = 0.29;
    top.receiveShadow = true;
    pickTable.add(leg, top);
    pickTable.position.copy(toThree(pickTableX, pickTableY, 0));
    root.add(pickTable);

    /* 3 个 40×40×40mm 料箱 (红=1, 绿=2, 蓝=3)，间距 110mm */
    const slotColors = [
      { id: 1, hex: 0xef4444, offY: 110 },
      { id: 2, hex: 0x10b981, offY: 0 },
      { id: 3, hex: 0x2563eb, offY: -110 },
    ];
    for (const sc of slotColors) {
      const box = new THREE.Mesh(
        new THREE.BoxGeometry(0.04, 0.04, 0.04),
        new THREE.MeshStandardMaterial({ color: sc.hex, roughness: 0.35, metalness: 0.1 })
      );
      const homePos = toThree(pickTableX, pickTableY + sc.offY, 0.32);
      box.position.copy(homePos);
      box.castShadow = true;
      root.add(box);
      blocks.push({
        car,
        colorId: sc.id,
        mesh: box,
        homePos: homePos.clone(),
        state: 'home', /* 'home' | 'carried' | 'dropped' */
      });
    }

    /* CP4 放料台（位于 x=4370mm） */
    const dropTable = new THREE.Group();
    const dLeg = new THREE.Mesh(new THREE.BoxGeometry(0.24, 0.28, 0.34), tableMat);
    dLeg.position.y = 0.14;
    dLeg.castShadow = true;
    const dTop = new THREE.Mesh(new THREE.BoxGeometry(0.26, 0.02, 0.36), topMat);
    dTop.position.y = 0.29;
    dTop.receiveShadow = true;
    dropTable.add(dLeg, dTop);
    dropTable.position.copy(toThree(4370, 560 * sign, 0));
    root.add(dropTable);
  }

  let gateAngle = -Math.PI * 0.45; /* 默认抬起 */

  function updateGate(closed, dt) {
    const target = closed ? 0 : -Math.PI * 0.45;
    gateAngle += (target - gateAngle) * Math.min(1, dt * 8);
    gatePivot.rotation.x = gateAngle;
    const c = closed ? 0xef4444 : 0x10b981;
    lampMat.color.setHex(c);
    lampMat.emissive.setHex(c);
  }

  function resetBlocks() {
    for (const b of blocks) {
      b.state = 'home';
      if (b.mesh.parent !== root) {
        root.add(b.mesh);
      }
      b.mesh.position.copy(b.homePos);
      b.mesh.rotation.set(0, 0, 0);
    }
  }

  function updateBlocks(carMode, targetColor, st, gripClosed, carrySlot) {
    if (st === 0 || st === 1) {
      resetBlocks();
      return;
    }
    const target = blocks.find((b) => b.car === carMode && b.colorId === targetColor);
    if (!target) return;

    /* CP2 抓取吸附 */
    if (target.state === 'home' && st === 14 && gripClosed && carrySlot) {
      target.state = 'carried';
      carrySlot.add(target.mesh);
      target.mesh.position.set(0, 0, 0);
      target.mesh.rotation.set(0, 0, 0);
    }
    /* CP4 释放到放料台 */
    if (target.state === 'carried' && st === 24 && !gripClosed) {
      target.state = 'dropped';
      root.add(target.mesh);
      target.mesh.position.copy(dropTargets[carMode] || target.homePos);
      target.mesh.rotation.set(0, 0, 0);
    }
  }

  return {
    root,
    updateGate,
    updateBlocks,
    resetBlocks,
  };
}
