import * as THREE from 'three';
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js';
import { DRACOLoader } from 'three/examples/jsm/loaders/DRACOLoader.js';

const gltfLoader = new GLTFLoader();
const dracoLoader = new DRACOLoader();
dracoLoader.setDecoderPath('https://www.gstatic.com/draco/versioned/decoders/1.5.7/');
gltfLoader.setDRACOLoader(dracoLoader);

const GROUP_RULES = [
  { key: 'wheelFL',  re: /^wheel_fl/i },
  { key: 'wheelFR',  re: /^wheel_fr/i },
  { key: 'wheelRL',  re: /^wheel_rl/i },
  { key: 'wheelRR',  re: /^wheel_rr/i },
  { key: 'gripperL', re: /^(gripper_l|grip_l|finger_l|jaw_l)/i },
  { key: 'gripperR', re: /^(gripper_r|grip_r|finger_r|jaw_r)/i },
  { key: 'wrist',    re: /^(wrist|manipulator|ee_|gripper_base)/i },
  { key: 'smallarm', re: /^(smallarm|small_arm|upper_shank|upperarm|forearm|j3)/i },
  { key: 'bigarm',   re: /^(bigarm|big_arm|lower_shank|lowerarm|triplate|j2)/i },
  { key: 'base',     re: /^(base|turret|yaw|rot|j1)(_|$)/i },
  { key: 'chassis',  re: /^(chassis|baselink|base_link|car|body)/i },
];

/**
 * 扫描 GLB 场景中的所有 Mesh，按名称规则 + 空间包围盒回退归类到 11 个刚体组（含 4 只独立麦轮）。
 */
export function classifyGlbMeshes(sceneRoot) {
  sceneRoot.updateMatrixWorld(true);
  const groups = {
    chassis: [],
    wheelFL: [],
    wheelFR: [],
    wheelRL: [],
    wheelRR: [],
    base: [],
    bigarm: [],
    smallarm: [],
    wrist: [],
    gripperL: [],
    gripperR: [],
  };
  const allMeshes = [];
  const box = new THREE.Box3();
  const center = new THREE.Vector3();

  sceneRoot.traverse((obj) => {
    if (!obj.isMesh) return;
    obj.castShadow = true;
    obj.receiveShadow = false;
    allMeshes.push(obj);

    const nm = obj.name || (obj.parent ? obj.parent.name : '');
    let matched = '';
    for (const rule of GROUP_RULES) {
      if (rule.re.test(nm)) {
        matched = rule.key;
        break;
      }
    }

    if (!matched) {
      /* 空间包围盒回退分类 */
      box.setFromObject(obj);
      box.getCenter(center);
      if (center.y < 0.22) {
        matched = 'chassis';
      } else if (center.x >= 0.30) {
        matched = center.z < -0.01 ? 'gripperL' : 'gripperR';
      } else if (center.x >= 0.215 && center.y < 0.335) {
        matched = 'wrist';
      } else if (center.y >= 0.335 && center.x >= 0.145) {
        matched = 'smallarm';
      } else if (center.y >= 0.295) {
        matched = 'bigarm';
      } else {
        matched = 'base';
      }
    }

    groups[matched].push(obj);
  });

  const counts = {};
  for (const [k, list] of Object.entries(groups)) {
    counts[k] = list.length;
  }
  return { groups, counts, totalMeshes: allMeshes.length };
}

export async function probeAndLoadGlb(url) {
  try {
    const head = await fetch(url, { method: 'HEAD' });
    if (!head.ok) return null;
    const ct = head.headers.get('content-type') || '';
    if (ct.includes('text/html')) return null;
  } catch {
    return null;
  }

  return new Promise((resolve) => {
    gltfLoader.load(
      url,
      (gltf) => resolve(gltf.scene),
      undefined,
      () => resolve(null)
    );
  });
}

export function loadGlbFromFile(file) {
  return new Promise((resolve, reject) => {
    const url = URL.createObjectURL(file);
    gltfLoader.load(
      url,
      (gltf) => {
        URL.revokeObjectURL(url);
        resolve(gltf.scene);
      },
      undefined,
      (err) => {
        URL.revokeObjectURL(url);
        reject(err);
      }
    );
  });
}

export function disposeObject3D(obj) {
  if (!obj) return;
  obj.traverse((child) => {
    if (child.geometry) child.geometry.dispose();
    if (child.material) {
      const mats = Array.isArray(child.material) ? child.material : [child.material];
      for (const m of mats) m.dispose();
    }
  });
}
