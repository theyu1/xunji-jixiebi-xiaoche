import * as THREE from 'three';
import { GLTFLoader } from 'three/examples/jsm/loaders/GLTFLoader.js';
import { DRACOLoader } from 'three/examples/jsm/loaders/DRACOLoader.js';

const gltfLoader = new GLTFLoader();
const dracoLoader = new DRACOLoader();
dracoLoader.setDecoderPath('https://www.gstatic.com/draco/versioned/decoders/1.5.7/');
gltfLoader.setDRACOLoader(dracoLoader);

const JOINT_PATTERNS = {
  chassis: ['chassis', 'baselink', 'base_link', 'car', 'body'],
  base: ['base', 'turret', 'yaw', 'rot', 'j1', 'axis1'],
  bigarm: ['bigarm', 'big_arm', 'lowerarm', 'lower_arm', 'j2', 'axis2'],
  smallarm: ['smallarm', 'small_arm', 'upperarm', 'upper_arm', 'forearm', 'j3', 'axis3'],
  gripperL: ['gripper_l', 'grip_l', 'finger_l', 'jaw_l', 'left_grip'],
  gripperR: ['gripper_r', 'grip_r', 'finger_r', 'jaw_r', 'right_grip'],
};

export function scanGlbNodes(sceneRoot) {
  const nodes = [];
  sceneRoot.traverse((obj) => {
    if (obj.isMesh) {
      obj.castShadow = true;
      obj.receiveShadow = false;
    }
    if (obj.name) {
      nodes.push({ name: obj.name, obj });
    }
  });

  const autoMap = {};
  for (const [key, keywords] of Object.entries(JOINT_PATTERNS)) {
    const found = nodes.find((n) => {
      const low = n.name.toLowerCase();
      return keywords.some((kw) => low === kw || low.includes(kw));
    });
    autoMap[key] = found ? found.name : '';
  }

  return { nodes, autoMap };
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
