import * as THREE from 'three';
import { ColladaLoader } from 'three/addons/loaders/ColladaLoader.js';
import { OBJLoader } from 'three/addons/loaders/OBJLoader.js';

const ASSETS = '/robot-assets/';
const METRES_TO_MM = 1000;
const ROBOT_SILVER = 0xaeb9c0;
const ROBOT_DARK_METAL = 0x3b4650;
const PAINTED_LINKS = new Set(['link_1', 'link_2', 'link_3', 'link_4', 'link_5']);

function fixedGroup(name) {
  const group = new THREE.Group();
  group.name = name;
  group.matrixAutoUpdate = false;
  return group;
}

function setMatrix(group, rows) {
  group.matrix.set(...rows.flat());
  group.matrixWorldNeedsUpdate = true;
}

function metalMaterial(source, cache, environmentMap) {
  const sourceColor = source?.color?.clone() ?? new THREE.Color(ROBOT_SILVER);
  const hsl = {};
  sourceColor.getHSL(hsl);
  const neutral = hsl.s < 0.16;
  const color = neutral
    ? new THREE.Color(hsl.l < 0.24 ? ROBOT_DARK_METAL : ROBOT_SILVER)
    : sourceColor;
  const key = `${color.getHexString()}:${source?.map?.uuid ?? ''}`;
  if (cache.has(key)) return cache.get(key);
  const material = new THREE.MeshPhysicalMaterial({
    color,
    map: source?.map ?? null,
    metalness: neutral ? (hsl.l < 0.24 ? 0.78 : 0.9) : 0.7,
    roughness: neutral ? (hsl.l < 0.24 ? 0.34 : 0.25) : 0.3,
    clearcoat: 0.28,
    clearcoatRoughness: 0.2,
    envMap: environmentMap ?? null,
    envMapIntensity: 1.0,
    side: THREE.DoubleSide,
  });
  material.name = source?.name ? `${source.name}-metal` : 'robot-metal';
  cache.set(key, material);
  return material;
}

function whitePaintMaterial(cache, environmentMap) {
  if (cache.has('white-paint')) return cache.get('white-paint');
  const material = new THREE.MeshPhysicalMaterial({
    color: 0xf1f2ef,
    metalness: 0.08,
    roughness: 0.3,
    clearcoat: 0.62,
    clearcoatRoughness: 0.18,
    envMap: environmentMap ?? null,
    envMapIntensity: 0.72,
    side: THREE.DoubleSide,
  });
  material.name = 'robot-white-baked-paint';
  cache.set('white-paint', material);
  return material;
}

function paintAccentMaterial(source, cache, environmentMap) {
  const color = source?.color?.clone() ?? new THREE.Color(ROBOT_DARK_METAL);
  const key = `paint-accent:${color.getHexString()}:${source?.map?.uuid ?? ''}`;
  if (cache.has(key)) return cache.get(key);
  const material = new THREE.MeshPhysicalMaterial({
    color,
    map: source?.map ?? null,
    metalness: 0.04,
    roughness: 0.38,
    clearcoat: 0.24,
    clearcoatRoughness: 0.28,
    envMap: environmentMap ?? null,
    envMapIntensity: 0.58,
    side: THREE.DoubleSide,
  });
  material.name = source?.name ? `${source.name}-paint-mark` : 'robot-paint-mark';
  cache.set(key, material);
  return material;
}

function paintedLinkMaterial(source, cache, environmentMap) {
  const sourceColor = source?.color?.clone() ?? new THREE.Color(ROBOT_SILVER);
  const hsl = {};
  sourceColor.getHSL(hsl);
  const lightNeutralBody = hsl.s < 0.16 && hsl.l >= 0.72;
  return lightNeutralBody
    ? whitePaintMaterial(cache, environmentMap)
    : paintAccentMaterial(source, cache, environmentMap);
}

async function loadLink(loader, visual, { materials, environmentMap }) {
  const collada = await loader.loadAsync(ASSETS + visual.file);
  const link = fixedGroup(visual.link);
  const origin = fixedGroup(`${visual.link}-visual`);
  const [roll, pitch, yaw] = visual.origin_rpy_rad;
  // The source robot uses the original Z-up mesh and URDF link origins.
  // Cancel the COLLADA loader's root conversion from Z-up to Y-up.
  collada.scene.updateMatrix();
  origin.matrix.makeRotationFromEuler(new THREE.Euler(roll, pitch, yaw, 'ZYX'));
  origin.matrix.setPosition(...visual.origin_xyz_m);
  origin.matrix.multiply(collada.scene.matrix.clone().invert());
  origin.add(collada.scene);
  link.add(origin);
  const meshes = [];
  const painted = PAINTED_LINKS.has(visual.link);
  link.traverse((object) => {
    if (!object.isMesh) return;
    const convert = (material) => (
      painted
        ? paintedLinkMaterial(material, materials, environmentMap)
        : metalMaterial(material, materials, environmentMap)
    );
    const converted = Array.isArray(object.material)
      ? object.material.map(convert)
      : convert(object.material);
    object.material = converted;
    object.userData.robotBaseMaterial = converted;
    object.castShadow = true;
    object.receiveShadow = true;
    meshes.push(object);
  });
  link.userData.robotMeshes = meshes;
  return link;
}

async function loadExtruder({ materials, environmentMap }) {
  const extruder = await new OBJLoader().loadAsync(`${ASSETS}extruder.obj`);
  extruder.name = 'extruder';
  // Rhino's OBJ uses +Y along the flange. Tool0 uses +Z in the same direction.
  extruder.rotation.x = Math.PI / 2;
  extruder.scale.setScalar(1 / METRES_TO_MM);
  const material = new THREE.MeshPhysicalMaterial({
    color: 0x87959e,
    metalness: 0.94,
    roughness: 0.27,
    clearcoat: 0.16,
    clearcoatRoughness: 0.2,
    envMap: environmentMap ?? null,
    envMapIntensity: 1.05,
    side: THREE.DoubleSide,
  });
  materials.set('extruder', material);
  extruder.traverse((object) => {
    if (object.isMesh) {
      object.material = material;
      object.castShadow = true;
      object.receiveShadow = true;
    }
  });
  return extruder;
}

export function createRobotPreview({ environmentMap = null } = {}) {
  const group = fixedGroup('kuka-kr10-r1100-2');
  group.visible = false;
  const robot = new THREE.Group();
  robot.scale.setScalar(METRES_TO_MM);
  robot.visible = false;
  const flange = fixedGroup('tool0');
  group.add(robot);
  robot.add(flange);
  let links;
  let pose;
  let assets;
  const materials = new Map();
  let highlightedJoints = '';
  const violationMaterial = new THREE.MeshStandardMaterial({
    color: 0xff3048,
    emissive: 0x4a0008,
    emissiveIntensity: 0.55,
    roughness: 0.46,
    metalness: 0.12,
    side: THREE.DoubleSide,
    toneMapped: false,
  });

  function violationJointIndex(violation) {
    const token = typeof violation === 'string'
      ? violation
      : violation?.joint ?? violation?.joint_name ?? '';
    const match = /^A([1-6])$/i.exec(String(token))
      ?? /joint_?([1-6])/i.exec(String(token));
    return match ? Number(match[1]) - 1 : -1;
  }

  function applyJointHighlights(violations) {
    if (!links) return;
    const violated = new Set(
      (violations ?? []).map(violationJointIndex).filter((index) => index >= 0),
    );
    const key = [...violated].sort().join(',');
    if (key === highlightedJoints) return;
    links.forEach((link, index) => {
      const active = index > 0 && violated.has(index - 1);
      for (const mesh of link.userData.robotMeshes ?? []) {
        mesh.material = active ? violationMaterial : mesh.userData.robotBaseMaterial;
      }
    });
    highlightedJoints = key;
  }

  function setPose(next, violations = next?.joint_limit_violations ?? []) {
    pose = next;
    robot.visible = Boolean(links && pose);
    if (!robot.visible) return;
    links.forEach((link, index) => setMatrix(link, pose.link_matrices[index]));
    const matrix = pose.flange_matrix ?? pose.matrix;
    if (matrix.length === 3) {
      const [x, y, z] = pose.position_mm.map((value) => value / METRES_TO_MM);
      const [a, b, c] = matrix;
      setMatrix(flange, [[...a, x], [...b, y], [...c, z], [0, 0, 0, 1]]);
    } else {
      setMatrix(flange, matrix);
    }
    applyJointHighlights(violations);
  }

  async function loadAssets() {
    const modelRequest = fetch(`${ASSETS}kr10_r1100_2.json`).then((response) => {
      if (!response.ok) throw new Error(`无法读取机械臂模型（HTTP ${response.status}）`);
      return response.json();
    });
    const materialContext = { materials, environmentMap };
    const [model, extruder] = await Promise.all([
      modelRequest,
      loadExtruder(materialContext),
    ]);
    const loader = new ColladaLoader();
    links = await Promise.all(
      model.visuals.map((visual) => loadLink(loader, visual, materialContext)),
    );
    robot.add(...links);
    flange.add(extruder);
    setPose(pose);
    return model;
  }

  return {
    group,
    load() {
      assets ??= loadAssets().catch((error) => {
        assets = undefined;
        throw error;
      });
      return assets;
    },
    setBaseFrame(matrix) {
      group.matrix.copy(matrix);
      group.matrixWorldNeedsUpdate = true;
    },
    setPose,
    setJointLimitViolations(violations) {
      applyJointHighlights(violations);
    },
    bounds(target = new THREE.Box3()) {
      return robot.visible ? target.setFromObject(group) : target.makeEmpty();
    },
  };
}
