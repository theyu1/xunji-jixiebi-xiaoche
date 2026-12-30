import * as THREE from 'three';

const LINE_Y = 0.003;

/**
 * 解析 ASCII DXF 的 ENTITIES 段，提取 LINE / ARC / CIRCLE / LWPOLYLINE 实体
 */
export function parseDxfEntities(text) {
  const rawLines = text.split(/\r?\n/);
  const entities = [];
  let inEntities = false;
  let cur = null;

  const flush = () => {
    if (cur) {
      entities.push(cur);
      cur = null;
    }
  };

  for (let i = 0; i < rawLines.length - 1; i += 2) {
    const code = parseInt(rawLines[i].trim(), 10);
    const val = rawLines[i + 1].trim();
    if (Number.isNaN(code)) continue;

    if (!inEntities) {
      if (code === 0 && val === 'SECTION' && i + 3 < rawLines.length) {
        const nextCode = parseInt(rawLines[i + 2].trim(), 10);
        const nextVal = rawLines[i + 3].trim();
        if (nextCode === 2 && nextVal === 'ENTITIES') {
          inEntities = true;
          i += 2;
        }
      }
      continue;
    }

    if (code === 0 && val === 'ENDSEC') {
      flush();
      break;
    }

    if (code === 0) {
      flush();
      if (val === 'LINE' || val === 'ARC' || val === 'CIRCLE' || val === 'LWPOLYLINE') {
        cur = { type: val, vertices: [], closed: false };
      } else {
        cur = null;
      }
      continue;
    }

    if (!cur) continue;

    if (cur.type === 'LINE') {
      if (code === 10) cur.x1 = parseFloat(val);
      else if (code === 20) cur.y1 = parseFloat(val);
      else if (code === 11) cur.x2 = parseFloat(val);
      else if (code === 21) cur.y2 = parseFloat(val);
    } else if (cur.type === 'ARC' || cur.type === 'CIRCLE') {
      if (code === 10) cur.cx = parseFloat(val);
      else if (code === 20) cur.cy = parseFloat(val);
      else if (code === 40) cur.r = parseFloat(val);
      else if (code === 50) cur.a1 = parseFloat(val);
      else if (code === 51) cur.a2 = parseFloat(val);
    } else if (cur.type === 'LWPOLYLINE') {
      if (code === 70) cur.closed = (parseInt(val, 10) & 1) === 1;
      else if (code === 10) cur.vertices.push({ x: parseFloat(val), y: 0, bulge: 0 });
      else if (code === 20 && cur.vertices.length > 0) cur.vertices[cur.vertices.length - 1].y = parseFloat(val);
      else if (code === 42 && cur.vertices.length > 0) cur.vertices[cur.vertices.length - 1].bulge = parseFloat(val);
    }
  }

  flush();
  return entities;
}

/**
 * 将带凸度 (bulge) 的折线段展开为 2D 点列
 */
function expandBulgeSegment(p1, p2, bulge, segs = 14) {
  if (!bulge || Math.abs(bulge) < 1e-6) return [p2];
  const dx = p2.x - p1.x;
  const dy = p2.y - p1.y;
  const chord = Math.hypot(dx, dy);
  if (chord < 1e-6) return [p2];

  const theta = 4 * Math.atan(bulge);
  const r = chord / (2 * Math.sin(Math.abs(theta) / 2));
  const midX = (p1.x + p2.x) * 0.5;
  const midY = (p1.y + p2.y) * 0.5;
  const distToCenter = Math.sqrt(Math.max(0, r * r - (chord * 0.5) * (chord * 0.5)));
  const sign = bulge > 0 ? 1 : -1;
  const dirSign = Math.abs(theta) > Math.PI ? -sign : sign;
  const nx = (-dy / chord) * dirSign;
  const ny = (dx / chord) * dirSign;
  const cx = midX + nx * distToCenter;
  const cy = midY + ny * distToCenter;

  const aStart = Math.atan2(p1.y - cy, p1.x - cx);
  const out = [];
  for (let i = 1; i <= segs; i++) {
    const a = aStart + (theta * i) / segs;
    out.push({ x: cx + r * Math.cos(a), y: cy + r * Math.sin(a) });
  }
  return out;
}

/**
 * 将实体列表采样为 2D 折线集合，并自动过滤外层图框、归一化缩放对齐至 7.5m × 4.5m 场地
 */
export function buildDxfTrackGroup(dxfText, lineMat, makeRibbonFn, lineWidth = 0.05) {
  const entities = parseDxfEntities(dxfText);
  if (entities.length === 0) return null;

  const rawPolys = [];
  for (const e of entities) {
    if (e.type === 'LINE') {
      if ([e.x1, e.y1, e.x2, e.y2].every(Number.isFinite)) {
        rawPolys.push([
          { x: e.x1, y: e.y1 },
          { x: e.x2, y: e.y2 },
        ]);
      }
    } else if (e.type === 'ARC') {
      if (![e.cx, e.cy, e.r, e.a1, e.a2].every(Number.isFinite) || e.r <= 0) continue;
      let a1 = (e.a1 * Math.PI) / 180;
      let a2 = (e.a2 * Math.PI) / 180;
      while (a2 <= a1 + 1e-6) a2 += Math.PI * 2;
      const segs = Math.max(12, Math.round(((a2 - a1) / (Math.PI * 2)) * 48));
      const pts = [];
      for (let i = 0; i <= segs; i++) {
        const a = a1 + ((a2 - a1) * i) / segs;
        pts.push({ x: e.cx + e.r * Math.cos(a), y: e.cy + e.r * Math.sin(a) });
      }
      rawPolys.push(pts);
    } else if (e.type === 'CIRCLE') {
      if (![e.cx, e.cy, e.r].every(Number.isFinite) || e.r <= 0) continue;
      const segs = 40;
      const pts = [];
      for (let i = 0; i <= segs; i++) {
        const a = (Math.PI * 2 * i) / segs;
        pts.push({ x: e.cx + e.r * Math.cos(a), y: e.cy + e.r * Math.sin(a) });
      }
      rawPolys.push(pts);
    } else if (e.type === 'LWPOLYLINE' && e.vertices.length >= 2) {
      const pts = [{ x: e.vertices[0].x, y: e.vertices[0].y }];
      const count = e.closed ? e.vertices.length : e.vertices.length - 1;
      for (let i = 0; i < count; i++) {
        const p1 = e.vertices[i];
        const p2 = e.vertices[(i + 1) % e.vertices.length];
        pts.push(...expandBulgeSegment(p1, p2, p1.bulge));
      }
      rawPolys.push(pts);
    }
  }

  if (rawPolys.length === 0) return null;

  /* 统计全部包围盒，自动判定比例尺 (1:10 图纸 / 1:1 mm / 1:1 m) */
  let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity;
  for (const poly of rawPolys) {
    for (const p of poly) {
      if (p.x < minX) minX = p.x;
      if (p.x > maxX) maxX = p.x;
      if (p.y < minY) minY = p.y;
      if (p.y > maxY) maxY = p.y;
    }
  }
  const spanX = maxX - minX;
  const spanY = maxY - minY;
  if (spanX < 1e-3 || spanY < 1e-3) return null;

  /* 过滤外层工程图纸边框（如 850×550 图幅框），保留 750×450 场地内实体 */
  const filteredPolys = rawPolys.filter((poly) => {
    if (poly.length !== 2) return true;
    const len = Math.hypot(poly[1].x - poly[0].x, poly[1].y - poly[0].y);
    const onOuterX = (Math.abs(poly[0].x - minX) < 1e-2 && Math.abs(poly[1].x - minX) < 1e-2) ||
                     (Math.abs(poly[0].x - maxX) < 1e-2 && Math.abs(poly[1].x - maxX) < 1e-2);
    const onOuterY = (Math.abs(poly[0].y - minY) < 1e-2 && Math.abs(poly[1].y - minY) < 1e-2) ||
                     (Math.abs(poly[0].y - maxY) < 1e-2 && Math.abs(poly[1].y - maxY) < 1e-2);
    if ((onOuterX && len > spanY * 0.92) || (onOuterY && len > spanX * 0.92)) {
      /* 若外框明显大于 7500×4500 比例（如 850×550），剔除图纸外框 */
      if (spanX > 800 && spanX < 1000) return false;
      if (spanX > 8000 && spanX < 10000) return false;
    }
    return true;
  });

  const activePolys = filteredPolys.length > 0 ? filteredPolys : rawPolys;

  /* 重新计算有效赛道包围盒与缩放系数 */
  let aMinX = Infinity, aMaxX = -Infinity, aMinY = Infinity, aMaxY = -Infinity;
  for (const poly of activePolys) {
    for (const p of poly) {
      if (p.x < aMinX) aMinX = p.x;
      if (p.x > aMaxX) aMaxX = p.x;
      if (p.y < aMinY) aMinY = p.y;
      if (p.y > aMaxY) aMaxY = p.y;
    }
  }
  const activeSpanX = aMaxX - aMinX;
  let scaleToM = 0.001; /* 默认 mm -> m */
  if (activeSpanX >= 500 && activeSpanX <= 1200) {
    scaleToM = 0.01; /* 1:10 工程图 (1 unit = 10mm) */
  } else if (activeSpanX >= 4 && activeSpanX <= 12) {
    scaleToM = 1.0; /* 已是米制 */
  }

  const cx = (aMinX + aMaxX) * 0.5;
  const cy = (aMinY + aMaxY) * 0.5;

  const group = new THREE.Group();
  group.name = 'DxfArenaTracks';

  for (const poly of activePolys) {
    const pts3 = poly.map(
      (p) => new THREE.Vector3((p.x - cx) * scaleToM + 2.9, LINE_Y, -(p.y - cy) * scaleToM)
    );
    const mesh = makeRibbonFn(pts3, lineWidth, lineMat);
    if (mesh) group.add(mesh);
  }

  return group.children.length > 0 ? group : null;
}

export async function probeAndLoadDxf(url) {
  try {
    const resp = await fetch(url);
    if (!resp.ok) return null;
    const ct = resp.headers.get('content-type') || '';
    if (ct.includes('text/html')) return null;
    const text = await resp.text();
    if (!text.includes('ENTITIES') || !text.includes('SECTION')) return null;
    return text;
  } catch {
    return null;
  }
}

export function loadDxfFromFile(file) {
  return file.text();
}
