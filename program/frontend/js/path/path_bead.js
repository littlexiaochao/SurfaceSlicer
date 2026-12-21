import * as THREE from 'three';

const ARC_STEPS = 8;
const RING_SIZE = 2 * (ARC_STEPS + 1);
const MIN_SEGMENT_LENGTH = 1e-8;
const MIN_JOIN_COSINE = -0.98;

// Compensate for the area of inscribed arcs while keeping the section's
// exact width and height. Both the stadium and elliptical profiles share it.
const arc = Array.from({ length: ARC_STEPS + 1 }, (_, i) => {
  const angle = (i / ARC_STEPS - 0.5) * Math.PI;
  const x = i === 0 || i === ARC_STEPS ? 0 : Math.cos(angle);
  return { x, z: Math.sin(angle), shift: x * (1 - x) };
});
let arcArea = 0;
let shiftArea = 0;
for (let i = 1; i < arc.length; i++) {
  const a = arc[i - 1];
  const b = arc[i];
  arcArea += (a.x + b.x) * (b.z - a.z);
  shiftArea += (a.shift + b.shift) * (b.z - a.z);
}
const areaCorrection = (Math.PI - arcArea) / shiftArea;
const profile = [
  ...arc.map(({ x, z, shift }) => [1, x + areaCorrection * shift, z]),
  ...arc.map(({ x, z, shift }) => [-1, -(x + areaCorrection * shift), -z]),
];

function grow(buffer, required) {
  if (required <= buffer.length) return buffer;
  const next = new buffer.constructor(Math.max(required, buffer.length * 2));
  next.set(buffer);
  return next;
}

function writeCap(index, offset, ring, reverse) {
  for (let i = 1; i < RING_SIZE - 1; i++) {
    index[offset++] = ring;
    index[offset++] = ring + i + Number(reverse);
    index[offset++] = ring + i + Number(!reverse);
  }
}

export function createBeadBuilder() {
  let vertices = new Float32Array(768);
  let indices = new Uint32Array(1536);
  let vertexCount = 0;
  let indexCount = 0;

  const tangent = new THREE.Vector3();
  const incoming = new THREE.Vector3();
  const up = new THREE.Vector3();
  const side = new THREE.Vector3();

  function appendRing(points, point, width, h) {
    const ring = vertexCount;
    vertexCount += RING_SIZE;
    vertices = grow(vertices, vertexCount * 3);
    const verticalRadius = h / 2;
    const straight = Math.max(0, (width - h) / 2);
    // Above the line width, the section becomes an ellipse with the same
    // prescribed width and local height, matching the extrusion calculation.
    const lateralRadius = Math.min(width, h) / 2;
    const px = points[point * 3];
    const py = points[point * 3 + 1];
    const pz = points[point * 3 + 2];
    for (let i = 0; i < RING_SIZE; i++) {
      const [half, x, z] = profile[i];
      const lateral = half * straight + x * lateralRadius;
      const depth = (z - 1) * verticalRadius;
      const offset = (ring + i) * 3;
      vertices[offset] = px + side.x * lateral + up.x * depth;
      vertices[offset + 1] = py + side.y * lateral + up.y * depth;
      vertices[offset + 2] = pz + side.z * lateral + up.z * depth;
    }
    return ring;
  }

  function appendCap(ring, reverse) {
    const end = indexCount + 3 * (RING_SIZE - 2);
    indices = grow(indices, end);
    writeCap(indices, indexCount, ring, reverse);
    indexCount = end;
  }

  function appendSides(first, last) {
    indices = grow(indices, indexCount + RING_SIZE * 6);
    for (let i = 0; i < RING_SIZE; i++) {
      const next = (i + 1) % RING_SIZE;
      indices[indexCount++] = first + i;
      indices[indexCount++] = first + next;
      indices[indexCount++] = last + next;
      indices[indexCount++] = first + i;
      indices[indexCount++] = last + next;
      indices[indexCount++] = last + i;
    }
  }

  function appendPath(path) {
    const { points, closed, line_width_mm: width, layer_thickness_mm: thickness,
      surface_normals: normals, segment_volume_mm3: volumes } = path;
    const pointCount = Math.floor(points.length / 3);
    const segmentCount = Math.max(0, pointCount - Number(!closed));
    const segments = new Array(segmentCount).fill(null);
    if (!Number.isFinite(width) || width <= 0 || !thickness || !volumes) return segments;

    const directions = new Float64Array(segmentCount * 3);
    const valid = new Uint8Array(segmentCount);
    for (let i = 0; i < segmentCount; i++) {
      const next = (i + 1) % pointCount;
      const a = thickness[i];
      const b = thickness[next];
      if (!Number.isFinite(a) || !Number.isFinite(b) || a <= 0 || b <= 0
          || !Number.isFinite(volumes[i]) || volumes[i] <= 0) continue;
      const dx = points[next * 3] - points[i * 3];
      const dy = points[next * 3 + 1] - points[i * 3 + 1];
      const dz = points[next * 3 + 2] - points[i * 3 + 2];
      const length = Math.hypot(dx, dy, dz);
      if (!Number.isFinite(length) || length <= MIN_SEGMENT_LENGTH) continue;
      directions[i * 3] = dx / length;
      directions[i * 3 + 1] = dy / length;
      directions[i * 3 + 2] = dz / length;
      valid[i] = 1;
    }

    const joins = new Uint8Array(pointCount);
    for (let i = Number(!closed); i < segmentCount; i++) {
      const previous = (i + segmentCount - 1) % segmentCount;
      if (!valid[i] || !valid[previous]) continue;
      tangent.fromArray(directions, i * 3);
      incoming.fromArray(directions, previous * 3);
      joins[i] = Number(tangent.dot(incoming) > MIN_JOIN_COSINE);
    }
    // Zero means the ring has not been emitted. Its index is stored plus one.
    const rings = new Uint32Array(pointCount);

    function ringAt(point, segment) {
      if (joins[point] && rings[point]) return rings[point] - 1;
      tangent.fromArray(directions, segment * 3);
      if (joins[point]) {
        tangent.fromArray(directions, point * 3);
        incoming.fromArray(directions, ((point + segmentCount - 1) % segmentCount) * 3);
        tangent.add(incoming).normalize();
      }
      const offset = point * 3;
      up.set(normals?.[offset] ?? 0, normals?.[offset + 1] ?? 0, normals?.[offset + 2] ?? 1);
      side.crossVectors(up, tangent);
      if (!Number.isFinite(side.lengthSq()) || side.lengthSq() < 1e-12) {
        up.set(0, 0, 1);
        if (Math.abs(tangent.z) > 0.95) up.set(1, 0, 0);
        side.crossVectors(up, tangent);
      }
      side.normalize();
      up.crossVectors(tangent, side);
      const ring = appendRing(points, point, width, thickness[point]);
      if (joins[point]) rings[point] = ring + 1;
      return ring;
    }

    for (let i = 0; i < segmentCount; i++) {
      if (!valid[i]) continue;
      const next = (i + 1) % pointCount;
      const first = ringAt(i, i);
      const last = ringAt(next, i);
      if (!joins[i]) appendCap(first, true);
      appendSides(first, last);
      if (!joins[next]) appendCap(last, false);
      segments[i] = {
        end: indexCount,
        head: joins[next] && next !== 0 ? last : null,
        tail: closed && joins[0] && next !== 0 ? rings[0] - 1 : null,
      };
    }
    return segments;
  }

  function finish() {
    const geometry = new THREE.BufferGeometry();
    geometry.setAttribute('position', new THREE.BufferAttribute(vertices.subarray(0, vertexCount * 3), 3));
    geometry.setIndex(new THREE.BufferAttribute(indices.subarray(0, indexCount), 1));
    if (indexCount) geometry.computeVertexNormals();
    geometry.setDrawRange(0, 0);
    return geometry;
  }

  return { appendPath, finish };
}

export function createBeadHead(reverse = false) {
  const geometry = new THREE.BufferGeometry();
  const index = new Uint16Array(3 * (RING_SIZE - 2));
  writeCap(index, 0, 0, reverse);
  geometry.setIndex(new THREE.BufferAttribute(index, 1));
  geometry.setAttribute('position', new THREE.BufferAttribute(new Float32Array(RING_SIZE * 3), 3)
    .setUsage(THREE.DynamicDrawUsage));
  return geometry;
}

export function updateBeadHead(head, bead, ring) {
  const from = bead.getAttribute('position').array;
  const position = head.getAttribute('position');
  position.array.set(from.subarray(ring * 3, (ring + RING_SIZE) * 3));
  position.needsUpdate = true;
  head.computeVertexNormals();
  head.computeBoundingSphere();
}
