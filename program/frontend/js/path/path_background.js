import * as THREE from 'three';

const BOX_GEOMETRY = new THREE.BoxGeometry(1, 1, 1);

export function createBackgroundPaths({ matcap = null } = {}) {
  const group = new THREE.Group();
  group.name = 'path-background-layers';
  const colorMaterial = new THREE.MeshMatcapMaterial({
    color: 0xffffff,
    matcap,
    side: THREE.DoubleSide,
    toneMapped: false,
  });
  const grayMaterial = new THREE.MeshMatcapMaterial({
    color: 0x858b96,
    matcap,
    side: THREE.DoubleSide,
    toneMapped: false,
  });
  const layers = new Map();
  let gray = false;
  let visibleRange = null;

  function typedArray(source, Type, length) {
    if (source instanceof ArrayBuffer) return new Type(source, 0, length);
    if (ArrayBuffer.isView(source)) {
      return new Type(source.buffer, source.byteOffset, length);
    }
    return new Type(source).subarray(0, length);
  }

  function applyAppearance(mesh) {
    mesh.material = gray ? grayMaterial : colorMaterial;
    mesh.instanceColor = gray ? null : mesh.userData.pathColors;
  }

  function disposeLayer(record) {
    if (!record?.mesh) return;
    record.mesh.removeFromParent();
    record.mesh.dispose();
    record.mesh = null;
  }

  function layerVisible(number) {
    return !visibleRange
      || (number >= visibleRange[0] && number <= visibleRange[1]);
  }

  function createLayerMesh(number, payload) {
    const count = payload.count;
    if (!count) return { count: 0, mesh: null, bounds: null };

    const matrixArray = typedArray(payload.matrices, Float32Array, count * 16);
    const colorArray = typedArray(payload.colors, Float32Array, count * 3);
    const matrixAttribute = new THREE.InstancedBufferAttribute(matrixArray, 16);
    const colorAttribute = new THREE.InstancedBufferAttribute(colorArray, 3);
    matrixAttribute.setUsage(THREE.StaticDrawUsage);
    colorAttribute.setUsage(THREE.StaticDrawUsage);

    // Construct empty and attach the transferred buffers directly. Passing `count`
    // here would initialize a temporary identity matrix for every instance first.
    const layerMesh = new THREE.InstancedMesh(BOX_GEOMETRY, colorMaterial, 0);
    layerMesh.name = `path-background-layer-${number}`;
    layerMesh.userData.layer = number;
    layerMesh.userData.pathColors = colorAttribute;
    layerMesh.instanceMatrix = matrixAttribute;
    layerMesh.instanceColor = colorAttribute;
    layerMesh.count = count;
    layerMesh.renderOrder = 18;
    layerMesh.castShadow = false;
    layerMesh.receiveShadow = false;
    layerMesh.matrixAutoUpdate = false;

    const [minX, minY, minZ, maxX, maxY, maxZ] = payload.bounds;
    layerMesh.boundingSphere = new THREE.Sphere(
      new THREE.Vector3(
        (minX + maxX) * 0.5,
        (minY + maxY) * 0.5,
        (minZ + maxZ) * 0.5,
      ),
      Math.hypot(maxX - minX, maxY - minY, maxZ - minZ) * 0.5 + 1e-4,
    );
    applyAppearance(layerMesh);
    layerMesh.visible = layerVisible(number);
    group.add(layerMesh);
    return { count, mesh: layerMesh, bounds: payload.bounds };
  }

  function setLayer(payload) {
    const number = payload?.layer;
    if (!Number.isInteger(number) || number < 1) return;
    disposeLayer(layers.get(number));
    layers.set(number, createLayerMesh(number, payload));
  }

  function prune(firstLayer, lastLayer) {
    visibleRange = [firstLayer, lastLayer];
    for (const [number, record] of layers) {
      if (number < firstLayer || number > lastLayer) {
        disposeLayer(record);
        layers.delete(number);
      } else if (record.mesh) {
        record.mesh.visible = true;
      }
    }
  }

  function commit() {
    let total = 0;
    for (const [number, record] of layers) {
      const visible = layerVisible(number);
      if (record.mesh) record.mesh.visible = visible;
      if (visible) total += record.count;
    }
    return total;
  }

  function clear() {
    for (const record of layers.values()) disposeLayer(record);
    layers.clear();
    visibleRange = null;
  }

  function setGray(enabled) {
    const next = Boolean(enabled);
    if (gray === next) return;
    gray = next;
    for (const record of layers.values()) {
      if (record.mesh) applyAppearance(record.mesh);
    }
  }

  function dispose() {
    clear();
    BOX_GEOMETRY.dispose();
    colorMaterial.dispose();
    grayMaterial.dispose();
  }

  return {
    group,
    setLayer,
    prune,
    commit,
    clear,
    setGray,
    dispose,
    hasLayer(number) { return layers.has(number); },
    get layerCount() { return layers.size; },
  };
}
