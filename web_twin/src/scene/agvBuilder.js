import * as THREE from 'three';

const COLOR_HEX = { 1: '#ef4444', 2: '#10b981', 3: '#3b82f6' };
const COLOR_NAME = { 1: '红', 2: '绿', 3: '蓝' };

function makeCarHudSprite() {
  const canvas = document.createElement('canvas');
  canvas.width = 256;
  canvas.height = 80;
  const ctx = canvas.getContext('2d');
  const tex = new THREE.CanvasTexture(canvas);
  tex.colorSpace = THREE.SRGBColorSpace;
  const mat = new THREE.SpriteMaterial({ map: tex, transparent: true, depthTest: false });
  const sprite = new THREE.Sprite(mat);
  sprite.scale.set(0.36, 0.11, 1);
  sprite.position.set(0, 0.44, 0);

  let lastKey = '';
  function update(carMode, targetColor) {
    const key = `${carMode}-${targetColor}`;
    if (key === lastKey) return;
    lastKey = key;
    ctx.clearRect(0, 0, 256, 80);
    ctx.fillStyle = 'rgba(7, 17, 31, 0.86)';
    ctx.beginPath();
    ctx.roundRect(6, 8, 244, 64, 14);
    ctx.fill();
    ctx.strokeStyle = carMode === 2 ? '#10b981' : '#3b82f6';
    ctx.lineWidth = 4;
    ctx.stroke();

    ctx.fillStyle = '#f8fafc';
    ctx.font = 'bold 28px "Microsoft YaHei", sans-serif';
    ctx.textAlign = 'left';
    ctx.textBaseline = 'middle';
    ctx.fillText(`小车 ${carMode}`, 22, 41);

    ctx.fillStyle = COLOR_HEX[targetColor] || '#94a3b8';
    ctx.beginPath();
    ctx.arc(154, 41, 11, 0, Math.PI * 2);
    ctx.fill();

    ctx.fillStyle = '#e2e8f0';
    ctx.font = 'bold 24px "Microsoft YaHei", sans-serif';
    ctx.fillText(`目标:${COLOR_NAME[targetColor] || '-'}`, 172, 41);
    tex.needsUpdate = true;
  }

  update(1, 1);
  return { sprite, update };
}

export function buildParametricAgv() {
  const root = new THREE.Group();
  root.name = 'ParametricAGV';

  /* 1. 底盘 (400mm × 316mm, +X 为车头) */
  const bodyMat = new THREE.MeshStandardMaterial({
    color: 0x1e3a5f,
    roughness: 0.42,
    metalness: 0.35,
  });
  const deckMat = new THREE.MeshStandardMaterial({
    color: 0x0f172a,
    roughness: 0.55,
    metalness: 0.25,
  });
  const accentMat = new THREE.MeshStandardMaterial({
    color: 0x38bdf8,
    emissive: 0x0284c7,
    emissiveIntensity: 0.45,
    roughness: 0.3,
  });

  const chassis = new THREE.Mesh(new THREE.BoxGeometry(0.40, 0.068, 0.23), bodyMat);
  chassis.position.set(0, 0.065, 0);
  chassis.castShadow = true;
  chassis.receiveShadow = true;
  root.add(chassis);

  const topDeck = new THREE.Mesh(new THREE.BoxGeometry(0.36, 0.014, 0.21), deckMat);
  topDeck.position.set(0, 0.106, 0);
  topDeck.castShadow = true;
  root.add(topDeck);

  /* 车头指示灯条 */
  const frontStrip = new THREE.Mesh(new THREE.BoxGeometry(0.012, 0.016, 0.18), accentMat);
  frontStrip.position.set(0.202, 0.075, 0);
  root.add(frontStrip);

  /* 8 路循迹传感器排灯（车头底部） */
  const trackerBar = new THREE.Mesh(
    new THREE.BoxGeometry(0.025, 0.012, 0.15),
    new THREE.MeshStandardMaterial({ color: 0x111827, roughness: 0.6 })
  );
  trackerBar.position.set(0.21, 0.022, 0);
  root.add(trackerBar);
  for (let i = 0; i < 8; i++) {
    const led = new THREE.Mesh(
      new THREE.BoxGeometry(0.006, 0.006, 0.008),
      new THREE.MeshBasicMaterial({ color: 0xef4444 })
    );
    led.position.set(0.223, 0.022, -0.056 + i * 0.016);
    root.add(led);
  }

  /* 4 只麦轮（外宽约 0.316m，轮径 0.075m） */
  const wheels = [];
  const wheelMat = new THREE.MeshStandardMaterial({ color: 0x1e293b, roughness: 0.75 });
  const rimMat = new THREE.MeshStandardMaterial({ color: 0xf59e0b, roughness: 0.35, metalness: 0.5 });
  const wheelCoords = [
    [0.13, 0.038, -0.14],
    [0.13, 0.038, 0.14],
    [-0.13, 0.038, -0.14],
    [-0.13, 0.038, 0.14],
  ];
  for (const [wx, wy, wz] of wheelCoords) {
    const wGroup = new THREE.Group();
    wGroup.position.set(wx, wy, wz);
    const tire = new THREE.Mesh(new THREE.CylinderGeometry(0.038, 0.038, 0.036, 20), wheelMat);
    tire.rotation.x = Math.PI / 2;
    tire.castShadow = true;
    const hub = new THREE.Mesh(new THREE.CylinderGeometry(0.02, 0.02, 0.04, 12), rimMat);
    hub.rotation.x = Math.PI / 2;
    /* 轮辐刻度，转动时肉眼可见 */
    const spoke = new THREE.Mesh(new THREE.BoxGeometry(0.05, 0.008, 0.042), accentMat);
    wGroup.add(tire, hub, spoke);
    root.add(wGroup);
    wheels.push(wGroup);
  }

  /* VL53L0X 激光测距红色光束 */
  const laserMat = new THREE.MeshBasicMaterial({
    color: 0xff2a2a,
    transparent: true,
    opacity: 0.65,
  });
  const laserGeo = new THREE.CylinderGeometry(0.003, 0.003, 1, 8);
  laserGeo.rotateZ(-Math.PI / 2);
  laserGeo.translate(0.5, 0, 0);
  const laserBeam = new THREE.Mesh(laserGeo, laserMat);
  laserBeam.position.set(0.205, 0.095, 0);
  laserBeam.scale.set(0.6, 1, 1);
  root.add(laserBeam);

  /* 2. 三轴机械臂 (140mm / 140mm / 126mm) */
  const jointMat = new THREE.MeshStandardMaterial({ color: 0x334155, metalness: 0.55, roughness: 0.35 });
  const linkMat = new THREE.MeshStandardMaterial({ color: 0x94a3b8, metalness: 0.45, roughness: 0.35 });
  const gripMat = new THREE.MeshStandardMaterial({ color: 0xf59e0b, roughness: 0.35, metalness: 0.3 });

  const basePivot = new THREE.Group();
  basePivot.name = 'Base';
  basePivot.position.set(0.02, 0.115, 0);
  root.add(basePivot);

  const turret = new THREE.Mesh(new THREE.CylinderGeometry(0.052, 0.06, 0.045, 24), jointMat);
  turret.position.y = 0.022;
  turret.castShadow = true;
  basePivot.add(turret);

  const bigPivot = new THREE.Group();
  bigPivot.name = 'Bigarm';
  bigPivot.position.set(0, 0.055, 0);
  basePivot.add(bigPivot);

  const bigLink = new THREE.Mesh(new THREE.BoxGeometry(0.026, 0.14, 0.028), linkMat);
  bigLink.position.set(0, 0.07, 0);
  bigLink.castShadow = true;
  const bigMotor = new THREE.Mesh(new THREE.CylinderGeometry(0.022, 0.022, 0.042, 16), jointMat);
  bigMotor.rotation.x = Math.PI / 2;
  bigPivot.add(bigLink, bigMotor);

  /* 小臂挂在大臂顶端 (0, 0.14, 0) */
  const smallPivot = new THREE.Group();
  smallPivot.name = 'Smallarm';
  smallPivot.position.set(0, 0.14, 0);
  bigPivot.add(smallPivot);

  const elbowJoint = new THREE.Mesh(new THREE.CylinderGeometry(0.018, 0.018, 0.036, 16), jointMat);
  elbowJoint.rotation.x = Math.PI / 2;
  const smallLink = new THREE.Mesh(new THREE.BoxGeometry(0.14, 0.022, 0.024), linkMat);
  smallLink.position.set(0.07, 0, 0);
  smallLink.castShadow = true;
  smallPivot.add(elbowJoint, smallLink);

  /* 末端手腕 + 126mm 水平夹爪（平行四边形保持水平） */
  const wristPivot = new THREE.Group();
  wristPivot.position.set(0.14, 0, 0);
  smallPivot.add(wristPivot);

  const eeBar = new THREE.Mesh(new THREE.BoxGeometry(0.08, 0.016, 0.036), jointMat);
  eeBar.position.set(0.04, 0, 0);
  eeBar.castShadow = true;
  wristPivot.add(eeBar);

  const gripL = new THREE.Group();
  gripL.name = 'Gripper_L';
  gripL.position.set(0.08, 0, -0.026);
  const jawL = new THREE.Mesh(new THREE.BoxGeometry(0.052, 0.022, 0.01), gripMat);
  jawL.position.set(0.024, 0, 0);
  gripL.add(jawL);

  const gripR = new THREE.Group();
  gripR.name = 'Gripper_R';
  gripR.position.set(0.08, 0, 0.026);
  const jawR = new THREE.Mesh(new THREE.BoxGeometry(0.052, 0.022, 0.01), gripMat);
  jawR.position.set(0.024, 0, 0);
  gripR.add(jawR);

  const carrySlot = new THREE.Group();
  carrySlot.position.set(0.105, -0.004, 0);
  wristPivot.add(gripL, gripR, carrySlot);

  /* 车顶悬浮 HUD 标牌 */
  const hud = makeCarHudSprite();
  root.add(hud.sprite);

  function setArmAngles(baseDeg, bigDeg, smallDeg, gripVal) {
    /* MCD 约定：Base 0°=+X 正值逆时针；Bigarm 90°=竖直向上，前伸减小；Smallarm 0°=水平向前 */
    basePivot.rotation.y = (baseDeg * Math.PI) / 180;
    const bigTilt = ((90 - bigDeg) * Math.PI) / 180;
    bigPivot.rotation.z = -bigTilt;
    /* 平行四边形机构：smallDeg 为绝对角，抵消大臂倾角 */
    const smallAbs = (smallDeg * Math.PI) / 180;
    smallPivot.rotation.z = bigTilt - smallAbs;
    wristPivot.rotation.z = smallAbs;

    const zOff = gripVal ? 0.019 : 0.036;
    gripL.position.z = -zOff;
    gripR.position.z = zOff;
  }

  function spinWheels(deltaDistM) {
    const dRot = -deltaDistM / 0.038;
    for (const w of wheels) {
      w.rotation.z += dRot;
    }
  }

  function updateLaser(vl53Online, vl53Mm, gatePaused) {
    if (!vl53Online) {
      laserBeam.visible = false;
      return;
    }
    laserBeam.visible = true;
    const len = Math.max(0.06, Math.min(1.2, (vl53Mm || 1200) * 0.001));
    laserBeam.scale.set(len, 1, 1);
    laserMat.color.setHex(gatePaused || vl53Mm <= 500 ? 0xff1e1e : 0x38bdf8);
  }

  setArmAngles(0, 90, 0, 0);

  return {
    root,
    carrySlot,
    setArmAngles,
    spinWheels,
    updateLaser,
    updateHud: hud.update,
  };
}
