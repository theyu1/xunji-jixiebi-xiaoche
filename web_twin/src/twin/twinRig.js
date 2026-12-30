import * as THREE from 'three';

/* 升级存储版本号，自动丢弃旧版单节点绑定缓存 */
const STORAGE_KEY = 'agv_rig_v2';

/* 从 STEP 真实 F686ZZ 轴承与连杆几何测得的精确铰链轴心（米制）与导出初角 */
const DEFAULT_CALIB = {
  originX: 0,
  originY: 0,
  thetaOff: 0,
  scale: 1,
  liftY: 0,
  yawFix: 0,
  /* STEP 导出时大臂前倾 35.4°（相对竖直）-> MCD 大臂角 54.6°；小臂下倾 54.6°（相对水平） */
  glbBigInitDeg: 54.6,
  glbSmallInitDeg: 54.6,
  baseZeroDeg: 0,
  pivots: {
    base:     [0.060, 0.225, -0.010],
    bigarm:   [0.060, 0.290, -0.010],
    smallarm: [0.141, 0.404, -0.010],
    wrist:    [0.222, 0.290, -0.010],
    gripperL: [0.298, 0.298, -0.026],
    gripperR: [0.298, 0.298,  0.007],
  },
};

function shortestAngleDiff(cur, tgt) {
  let d = (tgt - cur) % (Math.PI * 2);
  if (d > Math.PI) d -= Math.PI * 2;
  if (d < -Math.PI) d += Math.PI * 2;
  return d;
}

function makePivotGizmo(colorHex) {
  const g = new THREE.Group();
  const sphere = new THREE.Mesh(
    new THREE.SphereGeometry(0.012, 12, 12),
    new THREE.MeshBasicMaterial({ color: colorHex, depthTest: false })
  );
  sphere.renderOrder = 999;
  const axes = new THREE.AxesHelper(0.055);
  axes.renderOrder = 998;
  g.add(sphere, axes);
  g.visible = false;
  return g;
}

export class TwinRig {
  constructor(scene, parametricAgv) {
    this.scene = scene;
    this.parametricAgv = parametricAgv;
    this.rigRoot = new THREE.Group();
    this.rigRoot.name = 'AgvTwinRig';
    this.rigRoot.add(parametricAgv.root);
    scene.add(this.rigRoot);

    this.customWrapper = null;
    this.customRig = null; /* 重建后的嵌套枢轴骨架 */
    this.autoGroundOffset = 0;
    this.groupCounts = null;
    this.showGizmos = false;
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
        pivots: {
          ...structuredClone(DEFAULT_CALIB.pivots),
          ...(parsed.pivots || {}),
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
      /* ignore */
    }
  }

  resetCalib() {
    this.calib = structuredClone(DEFAULT_CALIB);
    this.applyCustomTransform();
    this.rebuildPivotPositions();
    this.saveCalib();
  }

  /**
   * 使用 pivot.attach(mesh) 在真实铰链轴心重建严格嵌套父子运动链：
   * Chassis -> BasePivot -> BigarmPivot -> SmallarmPivot -> WristPivot -> GripperL / GripperR
   */
  setCustomAgv(glbScene, groups, counts) {
    if (this.customWrapper) {
      this.rigRoot.remove(this.customWrapper);
    }

    const wrapper = new THREE.Group();
    wrapper.name = 'CustomAgvWrapper';
    wrapper.add(glbScene);
    this.rigRoot.add(wrapper);
    this.rigRoot.updateMatrixWorld(true);

    const p = this.calib.pivots;
    const chassisGroup = new THREE.Group();
    chassisGroup.name = 'ChassisGroup';

    const basePivot = new THREE.Group();
    basePivot.name = 'BasePivot';
    basePivot.position.set(...p.base);

    const bigarmPivot = new THREE.Group();
    bigarmPivot.name = 'BigarmPivot';
    bigarmPivot.position.set(
      p.bigarm[0] - p.base[0],
      p.bigarm[1] - p.base[1],
      p.bigarm[2] - p.base[2]
    );

    const smallarmPivot = new THREE.Group();
    smallarmPivot.name = 'SmallarmPivot';
    smallarmPivot.position.set(
      p.smallarm[0] - p.bigarm[0],
      p.smallarm[1] - p.bigarm[1],
      p.smallarm[2] - p.bigarm[2]
    );

    const wristPivot = new THREE.Group();
    wristPivot.name = 'WristPivot';
    wristPivot.position.set(
      p.wrist[0] - p.smallarm[0],
      p.wrist[1] - p.smallarm[1],
      p.wrist[2] - p.smallarm[2]
    );

    const gripperLPivot = new THREE.Group();
    gripperLPivot.name = 'GripperLPivot';
    gripperLPivot.position.set(
      p.gripperL[0] - p.wrist[0],
      p.gripperL[1] - p.wrist[1],
      p.gripperL[2] - p.wrist[2]
    );

    const gripperRPivot = new THREE.Group();
    gripperRPivot.name = 'GripperRPivot';
    gripperRPivot.position.set(
      p.gripperR[0] - p.wrist[0],
      p.gripperR[1] - p.wrist[1],
      p.gripperR[2] - p.wrist[2]
    );

    /* 夹爪两指内侧夹持面中心锚点（平行四连杆夹紧 40mm 料箱时两指内缩 dx=-7mm，
     * 锯齿夹持面覆盖 local x = 0.098..0.146m，锚点置于 0.120m 使 40mm 料箱稳稳嵌于两指正中） */
    const gripAnchor = new THREE.Group();
    gripAnchor.name = 'GripAnchor';
    gripAnchor.position.set(0.120, 0.007, 0);

    /* 为 4 只独立 CAD 麦轮在真实轮轴心创建旋转枢轴 */
    const wheelKeys = [
      { key: 'wheelFL', side: -1 },
      { key: 'wheelFR', side:  1 },
      { key: 'wheelRL', side: -1 },
      { key: 'wheelRR', side:  1 },
    ];
    const wheelPivots = [];
    const wBox = new THREE.Box3();
    const wCenter = new THREE.Vector3();

    /* 嵌套骨架 */
    wrapper.add(chassisGroup);
    chassisGroup.add(basePivot);
    basePivot.add(bigarmPivot);
    bigarmPivot.add(smallarmPivot);
    smallarmPivot.add(wristPivot);
    wristPivot.add(gripperLPivot, gripperRPivot, gripAnchor);

    for (const wk of wheelKeys) {
      const list = groups[wk.key] || [];
      if (list.length === 0) continue;
      wBox.makeEmpty();
      for (const m of list) wBox.expandByObject(m);
      wBox.getCenter(wCenter);
      const wp = new THREE.Group();
      wp.name = `${wk.key}Pivot`;
      wp.position.copy(wCenter);
      chassisGroup.add(wp);
      wheelPivots.push({ pivot: wp, side: wk.side, list });
    }

    /* 先刷新骨架世界矩阵，再通过 attach() 无位移挂载所有零件 */
    wrapper.updateMatrixWorld(true);

    const attachList = (pivot, list) => {
      for (const mesh of list) {
        pivot.attach(mesh);
      }
    };
    attachList(chassisGroup, groups.chassis);
    for (const wp of wheelPivots) {
      attachList(wp.pivot, wp.list);
    }
    attachList(basePivot, groups.base);
    attachList(bigarmPivot, groups.bigarm);
    attachList(smallarmPivot, groups.smallarm);
    attachList(wristPivot, groups.wrist);
    attachList(gripperLPivot, groups.gripperL);
    attachList(gripperRPivot, groups.gripperR);

    /* 移除原空壳 glbScene 节点 */
    wrapper.remove(glbScene);

    /* 为各铰链挂载可视化 Gizmo */
    const gizmos = {
      base:     makePivotGizmo(0x38bdf8),
      bigarm:   makePivotGizmo(0xf59e0b),
      smallarm: makePivotGizmo(0x10b981),
      wrist:    makePivotGizmo(0xa855f7),
      gripperL: makePivotGizmo(0xef4444),
      gripperR: makePivotGizmo(0xef4444),
    };
    basePivot.add(gizmos.base);
    bigarmPivot.add(gizmos.bigarm);
    smallarmPivot.add(gizmos.smallarm);
    wristPivot.add(gizmos.wrist);
    gripperLPivot.add(gizmos.gripperL);
    gripperRPivot.add(gizmos.gripperR);

    this.customWrapper = wrapper;
    this.customRig = {
      chassisGroup,
      wheelPivots,
      basePivot,
      bigarmPivot,
      smallarmPivot,
      wristPivot,
      gripperLPivot,
      gripperRPivot,
      gripperLBasePos: gripperLPivot.position.clone(),
      gripperRBasePos: gripperRPivot.position.clone(),
      gripAnchor,
      gizmos,
    };
    this.groupCounts = counts;
    this.setShowGizmos(this.showGizmos);

    /* 自动测算底盘轮底 min.y，精准贴地 y = 0.000 */
    wrapper.position.set(0, 0, 0);
    wrapper.scale.set(1, 1, 1);
    wrapper.updateMatrixWorld(true);
    const chassisBox = new THREE.Box3().setFromObject(chassisGroup);
    this.autoGroundOffset = isFinite(chassisBox.min.y) ? -chassisBox.min.y : 0;

    this.parametricAgv.root.visible = false;
    this.applyCustomTransform();
    this.applyCustomRigAngles(this.curBase, this.curBig, this.curSmall, this.curGrip);
  }

  /**
   * 微调某铰链轴心时保持已挂载零件世界位置不变（先暂存到 wrapper，移枢轴后再 attach 回去）
   */
  rebuildPivotPositions() {
    if (!this.customRig || !this.customWrapper) return;
    const r = this.customRig;
    const p = this.calib.pivots;

    /* 先将所有枢轴归零到导出态再调整轴心 */
    r.basePivot.rotation.set(0, 0, 0);
    r.bigarmPivot.rotation.set(0, 0, 0);
    r.smallarmPivot.rotation.set(0, 0, 0);
    r.wristPivot.rotation.set(0, 0, 0);
    r.gripperLPivot.rotation.set(0, 0, 0);
    r.gripperRPivot.rotation.set(0, 0, 0);
    r.gripperLPivot.position.copy(r.gripperLBasePos);
    r.gripperRPivot.position.copy(r.gripperRBasePos);
    this.customWrapper.updateMatrixWorld(true);

    const saved = [
      [r.basePivot,     r.basePivot.children.filter((c) => c.isMesh)],
      [r.bigarmPivot,   r.bigarmPivot.children.filter((c) => c.isMesh)],
      [r.smallarmPivot, r.smallarmPivot.children.filter((c) => c.isMesh)],
      [r.wristPivot,    r.wristPivot.children.filter((c) => c.isMesh)],
      [r.gripperLPivot, r.gripperLPivot.children.filter((c) => c.isMesh)],
      [r.gripperRPivot, r.gripperRPivot.children.filter((c) => c.isMesh)],
    ];
    for (const [, meshes] of saved) {
      for (const m of meshes) this.customWrapper.attach(m);
    }

    r.basePivot.position.set(...p.base);
    r.bigarmPivot.position.set(p.bigarm[0] - p.base[0], p.bigarm[1] - p.base[1], p.bigarm[2] - p.base[2]);
    r.smallarmPivot.position.set(p.smallarm[0] - p.bigarm[0], p.smallarm[1] - p.bigarm[1], p.smallarm[2] - p.bigarm[2]);
    r.wristPivot.position.set(p.wrist[0] - p.smallarm[0], p.wrist[1] - p.smallarm[1], p.wrist[2] - p.smallarm[2]);
    r.gripperLPivot.position.set(p.gripperL[0] - p.wrist[0], p.gripperL[1] - p.wrist[1], p.gripperL[2] - p.wrist[2]);
    r.gripperRPivot.position.set(p.gripperR[0] - p.wrist[0], p.gripperR[1] - p.wrist[1], p.gripperR[2] - p.wrist[2]);
    r.gripperLBasePos.copy(r.gripperLPivot.position);
    r.gripperRBasePos.copy(r.gripperRPivot.position);
    this.customWrapper.updateMatrixWorld(true);

    for (const [pivot, meshes] of saved) {
      for (const m of meshes) pivot.attach(m);
    }
    this.applyCustomRigAngles(this.curBase, this.curBig, this.curSmall, this.curGrip);
  }

  setShowGizmos(show) {
    this.showGizmos = !!show;
    if (!this.customRig) return;
    for (const g of Object.values(this.customRig.gizmos)) {
      g.visible = this.showGizmos;
    }
  }

  getGripAnchor() {
    return this.customRig ? this.customRig.gripAnchor : this.parametricAgv.carrySlot;
  }

  restoreParametric() {
    if (this.customWrapper) {
      this.rigRoot.remove(this.customWrapper);
      this.customWrapper = null;
      this.customRig = null;
      this.autoGroundOffset = 0;
      this.groupCounts = null;
    }
    this.parametricAgv.root.visible = true;
  }

  applyCustomTransform() {
    if (!this.customWrapper) return;
    const s = Number(this.calib.scale) || 1;
    this.customWrapper.scale.set(s, s, s);
    this.customWrapper.position.y = this.autoGroundOffset * s + (Number(this.calib.liftY) || 0);
    this.customWrapper.rotation.y = ((Number(this.calib.yawFix) || 0) * Math.PI) / 180;
  }

  applyCustomRigAngles(baseDeg, bigDeg, smallDeg, gripVal) {
    if (!this.customRig) return;
    const r = this.customRig;
    const DEG2RAD = Math.PI / 180;

    /* 1. 底座：0° 朝车头 +X，+90° 逆时针转向小车左侧，-90° 顺时针转向小车右侧 */
    r.basePivot.rotation.y = (baseDeg + (Number(this.calib.baseZeroDeg) || 0)) * DEG2RAD;

    /* 2. 大臂：STEP 导出角 glbBigInitDeg=54.6°；输入 90° 时逆时针转 +35.4° 至竖直向上 */
    const bigInit = Number(this.calib.glbBigInitDeg ?? 54.6);
    const bigRotZ = (bigDeg - bigInit) * DEG2RAD;
    r.bigarmPivot.rotation.z = bigRotZ;

    /* 3. 小臂：STEP 导出时下倾 glbSmallInitDeg=54.6°；输入 0° 时保持水平向前 (+X) */
    const smallInit = Number(this.calib.glbSmallInitDeg ?? 54.6);
    const smallWorldRotZ = (smallInit - smallDeg) * DEG2RAD;
    const smallRotZ = smallWorldRotZ - bigRotZ;
    r.smallarmPivot.rotation.z = smallRotZ;

    /* 4. 腕部平行四边形自动水平补偿：抵消大臂 + 小臂旋转，夹爪始终保持水平 */
    r.wristPivot.rotation.z = -(bigRotZ + smallRotZ);

    /* 5. 平行四连杆平移夹爪（两指始终保持平行，不呈剪刀式张角）：
     *    GLB 导出态为两指闭合；gripVal=1 时两指平移外展至 ±20mm 贴合 40mm 料箱（沿曲柄弧微缩 dx=-7mm），
     *    gripVal=0 时两指平移外展至 ±32mm 敞开避让（沿曲柄弧后缩 dx=-18mm）。
     */
    const t = Math.max(0, Math.min(1, Number(gripVal) || 0)); /* 0=敞开, 1=夹紧40mm料箱 */
    const openZ = 0.032 + (0.020 - 0.032) * t;
    const retractX = -0.018 + (-0.007 - -0.018) * t;
    r.gripperLPivot.rotation.set(0, 0, 0);
    r.gripperRPivot.rotation.set(0, 0, 0);
    r.gripperLPivot.position.set(
      r.gripperLBasePos.x + retractX,
      r.gripperLBasePos.y,
      r.gripperLBasePos.z - openZ
    );
    r.gripperRPivot.position.set(
      r.gripperRBasePos.x + retractX,
      r.gripperRBasePos.y,
      r.gripperRBasePos.z + openZ
    );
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

  update(dt, manualArm = null) {
    const tx = (this.tgt.xMm + (Number(this.calib.originX) || 0)) * 0.001;
    const tz = -(this.tgt.yMm + (Number(this.calib.originY) || 0)) * 0.001;
    const tyaw = ((this.tgt.thDeg + (Number(this.calib.thetaOff) || 0)) * Math.PI) / 180;

    const tgtBase = manualArm ? manualArm.base : this.tgt.baseDeg;
    const tgtBig = manualArm ? manualArm.big : this.tgt.bigDeg;
    const tgtSmall = manualArm ? manualArm.small : this.tgt.smallDeg;
    const tgtGrip = manualArm ? manualArm.grip : this.tgt.grip;

    if (!this.inited || Math.hypot(tx - this.curX, tz - this.curZ) > 1.2) {
      this.curX = tx;
      this.curZ = tz;
      this.curYaw = tyaw;
      this.curBase = tgtBase;
      this.curBig = tgtBig;
      this.curSmall = tgtSmall;
      this.curGrip = tgtGrip;
      this.inited = true;
    } else {
      const k = 1 - Math.exp(-14 * dt);
      const prevX = this.curX;
      const prevZ = this.curZ;
      const prevYaw = this.curYaw;
      this.curX += (tx - this.curX) * k;
      this.curZ += (tz - this.curZ) * k;
      this.curYaw += shortestAngleDiff(this.curYaw, tyaw) * k;

      const dx = this.curX - prevX;
      const dz = this.curZ - prevZ;
      const dYaw = shortestAngleDiff(prevYaw, this.curYaw);
      const fwdDot = dx * Math.cos(this.curYaw) - dz * Math.sin(this.curYaw);
      this.parametricAgv.spinWheels(fwdDot);

      /* 驱动真实 CAD 四只麦轮同步滚转（前行 + 差速转向） */
      if (this.customRig && this.customRig.wheelPivots) {
        const wheelRadius = 0.0565;
        const halfTrack = 0.176;
        for (const wp of this.customRig.wheelPivots) {
          const ds = fwdDot + wp.side * dYaw * halfTrack;
          wp.pivot.rotation.z -= ds / wheelRadius;
        }
      }

      const ka = 1 - Math.exp(-14 * dt);
      this.curBase += (tgtBase - this.curBase) * ka;
      this.curBig += (tgtBig - this.curBig) * ka;
      this.curSmall += (tgtSmall - this.curSmall) * ka;
      this.curGrip += (tgtGrip - this.curGrip) * ka;
    }

    this.rigRoot.position.set(this.curX, 0, this.curZ);
    this.rigRoot.rotation.y = this.curYaw;

    this.parametricAgv.setArmAngles(this.curBase, this.curBig, this.curSmall, this.curGrip);
    this.parametricAgv.updateLaser(this.tgt.vl53Online, this.tgt.vl53Mm, this.tgt.gatePaused);
    this.parametricAgv.updateHud(this.tgt.carMode, this.tgt.targetColor);

    if (this.customRig) {
      this.applyCustomRigAngles(this.curBase, this.curBig, this.curSmall, this.curGrip);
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

  getWorldPosition(out = new THREE.Vector3()) {
    return out.set(this.curX, 0.12, this.curZ);
  }
}
