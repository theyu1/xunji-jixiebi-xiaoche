import * as THREE from 'three';

const STORAGE_KEY = 'agv_twin_calib_v1';

const DEFAULT_CALIB = {
  originX: 0,
  originY: 0,
  thetaOff: 0,
  scale: 1,
  liftY: 0,
  yawFix: 0,
  joints: {
    base:     { node: '', axis: 'y', sign: 1, offset: 0 },
    bigarm:   { node: '', axis: 'z', sign: -1, offset: -90 },
    smallarm: { node: '', axis: 'z', sign: -1, offset: 0 },
    gripperL: { node: '', axis: 'y', sign: 1, offset: 0 },
    gripperR: { node: '', axis: 'y', sign: -1, offset: 0 },
  },
};

function shortestAngleDiff(cur, tgt) {
  let d = (tgt - cur) % (Math.PI * 2);
  if (d > Math.PI) d -= Math.PI * 2;
  if (d < -Math.PI) d += Math.PI * 2;
  return d;
}

export class TwinRig {
  constructor(scene, parametricAgv) {
    this.scene = scene;
    this.parametricAgv = parametricAgv;
    this.rigRoot = new THREE.Group();
    this.rigRoot.name = 'AgvTwinRig';
    this.rigRoot.add(parametricAgv.root);
    scene.add(this.rigRoot);

    this.customAgv = null;
    this.customNodes = new Map();
    this.calib = this.loadCalib();

    /* 当前平滑状态 */
    this.curX = 0;
    this.curZ = -1.4;
    this.curYaw = 0;
    this.curBase = 0;
    this.curBig = 90;
    this.curSmall = 0;
    this.curGrip = 0;
    this.inited = false;

    /* 目标状态 */
    this.tgt = {
      xMm: 0,
      yMm: 1400,
      thDeg: 0,
      baseDeg: 0,
      bigDeg: 90,
      smallDeg: 0,
      grip: 0,
      carMode: 1,
      targetColor: 1,
      vl53Online: 1,
      vl53Mm: 1200,
      gatePaused: 0,
    };

    /* 实时运行轨迹尾迹线 */
    this.maxTrail = 900;
    this.trailPts = new Float32Array(this.maxTrail * 3);
    this.trailCount = 0;
    this.lastTrailPos = new THREE.Vector3(999, 0, 999);
    this.trailGeo = new THREE.BufferGeometry();
    this.trailGeo.setAttribute('position', new THREE.BufferAttribute(this.trailPts, 3));
    this.trailGeo.setDrawRange(0, 0);
    this.trailLine = new THREE.Line(
      this.trailGeo,
      new THREE.LineBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.85 })
    );
    this.trailLine.frustumCulled = false;
    scene.add(this.trailLine);
  }

  loadCalib() {
    try {
      const raw = localStorage.getItem(STORAGE_KEY);
      if (!raw) return structuredClone(DEFAULT_CALIB);
      const parsed = JSON.parse(raw);
      return {
        ...structuredClone(DEFAULT_CALIB),
        ...parsed,
        joints: {
          ...structuredClone(DEFAULT_CALIB.joints),
          ...(parsed.joints || {}),
        },
      };
    } catch {
      return structuredClone(DEFAULT_CALIB);
    }
  }

  saveCalib() {
    try {
      localStorage.setItem(STORAGE_KEY, JSON.stringify(this.calib));
    } catch {
      /* ignore quota errors */
    }
  }

  resetCalib() {
    this.calib = structuredClone(DEFAULT_CALIB);
    this.applyCustomTransform();
    this.saveCalib();
  }

  setCustomAgv(glbScene, nodes, autoMap) {
    if (this.customAgv) {
      this.rigRoot.remove(this.customAgv);
    }
    this.customAgv = glbScene;
    this.customNodes.clear();
    for (const n of nodes) {
      this.customNodes.set(n.name, n.obj);
    }
    for (const key of ['base', 'bigarm', 'smallarm', 'gripperL', 'gripperR']) {
      if (!this.calib.joints[key].node && autoMap[key]) {
        this.calib.joints[key].node = autoMap[key];
      }
    }
    this.parametricAgv.root.visible = false;
    this.rigRoot.add(this.customAgv);
    this.applyCustomTransform();
    this.saveCalib();
  }

  restoreParametric() {
    if (this.customAgv) {
      this.rigRoot.remove(this.customAgv);
      this.customAgv = null;
      this.customNodes.clear();
    }
    this.parametricAgv.root.visible = true;
  }

  applyCustomTransform() {
    if (!this.customAgv) return;
    const s = Number(this.calib.scale) || 1;
    this.customAgv.scale.set(s, s, s);
    this.customAgv.position.y = Number(this.calib.liftY) || 0;
    this.customAgv.rotation.y = ((Number(this.calib.yawFix) || 0) * Math.PI) / 180;
  }

  clearTrail() {
    this.trailCount = 0;
    this.trailGeo.setDrawRange(0, 0);
    this.lastTrailPos.set(999, 0, 999);
  }

  setTargetFromTelemetry(d) {
    this.tgt.xMm = Number(d.mcd_x ?? 0);
    this.tgt.yMm = Number(d.mcd_y ?? (d.car_mode === 2 ? -1400 : 1400));
    this.tgt.thDeg = Number(d.mcd_th ?? 0);
    this.tgt.baseDeg = Number(d.mcd_b ?? 0);
    this.tgt.bigDeg = Number(d.mcd_l ?? 90);
    this.tgt.smallDeg = Number(d.mcd_s ?? 0);
    this.tgt.grip = Number(d.mcd_g ?? 0);
    this.tgt.carMode = Number(d.car_mode ?? 1);
    this.tgt.targetColor = Number(d.target_color ?? 1);
    this.tgt.vl53Online = Number(d.vl53_online ?? 1);
    this.tgt.vl53Mm = Number(d.vl53_mm ?? 1200);
    this.tgt.gatePaused = Number(d.gate_paused ?? 0);
  }

  update(dt) {
    const tx = (this.tgt.xMm + (Number(this.calib.originX) || 0)) * 0.001;
    const tz = -(this.tgt.yMm + (Number(this.calib.originY) || 0)) * 0.001;
    const tyaw = ((this.tgt.thDeg + (Number(this.calib.thetaOff) || 0)) * Math.PI) / 180;

    if (!this.inited || Math.hypot(tx - this.curX, tz - this.curZ) > 1.2) {
      this.curX = tx;
      this.curZ = tz;
      this.curYaw = tyaw;
      this.curBase = this.tgt.baseDeg;
      this.curBig = this.tgt.bigDeg;
      this.curSmall = this.tgt.smallDeg;
      this.curGrip = this.tgt.grip;
      this.inited = true;
    } else {
      const k = 1 - Math.exp(-14 * dt);
      const prevX = this.curX;
      const prevZ = this.curZ;
      this.curX += (tx - this.curX) * k;
      this.curZ += (tz - this.curZ) * k;
      this.curYaw += shortestAngleDiff(this.curYaw, tyaw) * k;

      const dx = this.curX - prevX;
      const dz = this.curZ - prevZ;
      const fwdDot = dx * Math.cos(this.curYaw) - dz * Math.sin(this.curYaw);
      this.parametricAgv.spinWheels(fwdDot);

      const ka = 1 - Math.exp(-12 * dt);
      this.curBase += (this.tgt.baseDeg - this.curBase) * ka;
      this.curBig += (this.tgt.bigDeg - this.curBig) * ka;
      this.curSmall += (this.tgt.smallDeg - this.curSmall) * ka;
      this.curGrip = this.tgt.grip;
    }

    this.rigRoot.position.set(this.curX, 0, this.curZ);
    this.rigRoot.rotation.y = this.curYaw;

    this.parametricAgv.setArmAngles(this.curBase, this.curBig, this.curSmall, this.curGrip);
    this.parametricAgv.updateLaser(this.tgt.vl53Online, this.tgt.vl53Mm, this.tgt.gatePaused);
    this.parametricAgv.updateHud(this.tgt.carMode, this.tgt.targetColor);

    if (this.customAgv) {
      this.driveCustomJoint('base', this.curBase);
      this.driveCustomJoint('bigarm', this.curBig);
      this.driveCustomJoint('smallarm', this.curSmall);
      const gripDeg = this.curGrip ? 22 : 0;
      this.driveCustomJoint('gripperL', gripDeg);
      this.driveCustomJoint('gripperR', gripDeg);
    }

    /* 追加地面轨迹尾迹 */
    if (Math.hypot(this.curX - this.lastTrailPos.x, this.curZ - this.lastTrailPos.z) >= 0.03) {
      if (this.trailCount >= this.maxTrail) {
        this.trailPts.copyWithin(0, 3);
        this.trailCount = this.maxTrail - 1;
      }
      const idx = this.trailCount * 3;
      this.trailPts[idx] = this.curX;
      this.trailPts[idx + 1] = 0.012;
      this.trailPts[idx + 2] = this.curZ;
      this.trailCount++;
      this.lastTrailPos.set(this.curX, 0.012, this.curZ);
      this.trailGeo.attributes.position.needsUpdate = true;
      this.trailGeo.setDrawRange(0, this.trailCount);
    }
  }

  driveCustomJoint(key, degVal) {
    const cfg = this.calib.joints[key];
    if (!cfg || !cfg.node) return;
    const obj = this.customNodes.get(cfg.node);
    if (!obj) return;
    const rad = (((degVal + (Number(cfg.offset) || 0)) * (Number(cfg.sign) || 1)) * Math.PI) / 180;
    const axis = cfg.axis || 'y';
    obj.rotation[axis] = rad;
  }

  getWorldPosition(out = new THREE.Vector3()) {
    return out.set(this.curX, 0.12, this.curZ);
  }
}
