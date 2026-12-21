const ROLE_HEX = {
  outer_wall: 0xf2a94d,
  inner_wall: 0xefd888,
  top_solid: 0xfa7998,
  bottom_solid: 0xaf8cf0,
  sparse_infill: 0x64dfc8,
  flow_calibration: 0x9cdd77,
  travel: 0x8495ae,
  blocked_travel: 0xff6d75,
};

export const ROLE_COLORS = ROLE_HEX;

const MIN_SEGMENT_LENGTH = 1e-8;
const VOLUME_ROLE_RGB = Object.fromEntries(
  Object.entries(ROLE_HEX)
    .filter(([role]) => role !== 'travel' && role !== 'blocked_travel')
    .map(([role, value]) => [role, [
      srgbToLinear(((value >> 16) & 255) / 255),
      srgbToLinear(((value >> 8) & 255) / 255),
      srgbToLinear((value & 255) / 255),
    ]]),
);

function srgbToLinear(channel) {
  return channel <= 0.04045 ? channel / 12.92 : ((channel + 0.055) / 1.055) ** 2.4;
}

function finitePositive(value) {
  return Number.isFinite(value) && value > 0;
}

function normalAt(normals, offset) {
  if (!normals || normals.length < offset + 3) return [0, 0, 1];
  const x = normals[offset];
  const y = normals[offset + 1];
  const z = normals[offset + 2];
  if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(z)
      || x * x + y * y + z * z < 1e-12) return [0, 0, 1];
  return [x, y, z];
}

function projectedNormal(normal, tangent) {
  const dot = normal[0] * tangent[0] + normal[1] * tangent[1] + normal[2] * tangent[2];
  let x = normal[0] - tangent[0] * dot;
  let y = normal[1] - tangent[1] * dot;
  let z = normal[2] - tangent[2] * dot;
  let length = Math.hypot(x, y, z);
  if (length < 1e-5) {
    const fallback = Math.abs(tangent[2]) > 0.95 ? [1, 0, 0] : [0, 0, 1];
    const fallbackDot = fallback[0] * tangent[0] + fallback[1] * tangent[1] + fallback[2] * tangent[2];
    x = fallback[0] - tangent[0] * fallbackDot;
    y = fallback[1] - tangent[1] * fallbackDot;
    z = fallback[2] - tangent[2] * fallbackDot;
    length = Math.hypot(x, y, z);
  }
  if (length < 1e-8) return [0, 0, 1];
  return [x / length, y / length, z / length];
}

/**
 * Build closed-box transforms and colors for all extruded segments in one layer.
 */
export function buildRibbonArrays(layer) {
  const records = [];
  let capacity = 0;
  for (const path of layer?.paths ?? []) {
    const color = VOLUME_ROLE_RGB[path.role];
    const points = path.points;
    const width = path.line_width_mm;
    const thickness = path.layer_thickness_mm;
    const volumes = path.segment_volume_mm3;
    if (!color || !points || points.length < 6 || !finitePositive(width)
        || !Array.isArray(thickness) || !Array.isArray(volumes)) continue;
    const pointCount = Math.floor(points.length / 3);
    const segmentCount = pointCount - Number(!path.closed);
    if (segmentCount <= 0) continue;
    records.push({ path, color, pointCount, segmentCount, width, thickness, volumes });
    capacity += segmentCount;
  }

  if (!capacity) {
    return {
      count: 0,
      bounds: null,
      matrices: new Float32Array(0),
      colors: new Float32Array(0),
    };
  }

  let matrices = new Float32Array(capacity * 16);
  let colors = new Float32Array(capacity * 3);
  let count = 0;
  let minX = Infinity, minY = Infinity, minZ = Infinity;
  let maxX = -Infinity, maxY = -Infinity, maxZ = -Infinity;

  for (const { path, color, pointCount, segmentCount, width, thickness, volumes } of records) {
    const { points, closed, surface_normals: normals } = path;
    for (let i = 0; i < segmentCount; i += 1) {
      const next = closed ? (i + 1) % pointCount : i + 1;
      const height0 = thickness[i];
      const height1 = thickness[next];
      const volume = volumes[i];
      if (!finitePositive(height0) || !finitePositive(height1) || !finitePositive(volume)) continue;

      const a = i * 3;
      const b = next * 3;
      const x0 = points[a], y0 = points[a + 1], z0 = points[a + 2];
      const x1 = points[b], y1 = points[b + 1], z1 = points[b + 2];
      const length = Math.hypot(x1 - x0, y1 - y0, z1 - z0);
      if (!Number.isFinite(length) || length <= MIN_SEGMENT_LENGTH) continue;

      const normal0 = normalAt(normals, a);
      const normal1 = normalAt(normals, b);
      const tangent = [(x1 - x0) / length, (y1 - y0) / length, (z1 - z0) / length];
      const first = projectedNormal(normal0, tangent);
      const second = projectedNormal(normal1, tangent);
      let nx = first[0] + second[0];
      let ny = first[1] + second[1];
      let nz = first[2] + second[2];
      let normalLength = Math.hypot(nx, ny, nz);
      if (normalLength < 1e-8) {
        [nx, ny, nz] = first;
        normalLength = 1;
      }
      nx /= normalLength;
      ny /= normalLength;
      nz /= normalLength;

      let lateralX = ny * tangent[2] - nz * tangent[1];
      let lateralY = nz * tangent[0] - nx * tangent[2];
      let lateralZ = nx * tangent[1] - ny * tangent[0];
      let lateralLength = Math.hypot(lateralX, lateralY, lateralZ);
      if (lateralLength < 1e-8) {
        lateralX = tangent[1];
        lateralY = -tangent[0];
        lateralZ = 0;
        lateralLength = Math.hypot(lateralX, lateralY, lateralZ) || 1;
      }
      lateralX /= lateralLength;
      lateralY /= lateralLength;
      lateralZ /= lateralLength;

      // Re-orthogonalize the normal so the box basis stays well conditioned.
      nx = tangent[1] * lateralZ - tangent[2] * lateralY;
      ny = tangent[2] * lateralX - tangent[0] * lateralZ;
      nz = tangent[0] * lateralY - tangent[1] * lateralX;
      normalLength = Math.hypot(nx, ny, nz) || 1;
      nx /= normalLength;
      ny /= normalLength;
      nz /= normalLength;

      const height = (height0 + height1) * 0.5;
      const centerX = (x0 + x1) * 0.5 - nx * height * 0.5;
      const centerY = (y0 + y1) * 0.5 - ny * height * 0.5;
      const centerZ = (z0 + z1) * 0.5 - nz * height * 0.5;
      const matrix = count * 16;
      matrices[matrix] = lateralX * width;
      matrices[matrix + 1] = lateralY * width;
      matrices[matrix + 2] = lateralZ * width;
      matrices[matrix + 3] = 0;
      matrices[matrix + 4] = nx * height;
      matrices[matrix + 5] = ny * height;
      matrices[matrix + 6] = nz * height;
      matrices[matrix + 7] = 0;
      matrices[matrix + 8] = tangent[0] * length;
      matrices[matrix + 9] = tangent[1] * length;
      matrices[matrix + 10] = tangent[2] * length;
      matrices[matrix + 11] = 0;
      matrices[matrix + 12] = centerX;
      matrices[matrix + 13] = centerY;
      matrices[matrix + 14] = centerZ;
      matrices[matrix + 15] = 1;
      const colorOffset = count * 3;
      colors[colorOffset] = color[0];
      colors[colorOffset + 1] = color[1];
      colors[colorOffset + 2] = color[2];
      count += 1;

      // Beads extend a full local thickness below the centerline.
      const margin = Math.max(width, height0, height1);
      minX = Math.min(minX, x0 - margin, x1 - margin);
      minY = Math.min(minY, y0 - margin, y1 - margin);
      minZ = Math.min(minZ, z0 - margin, z1 - margin);
      maxX = Math.max(maxX, x0 + margin, x1 + margin);
      maxY = Math.max(maxY, y0 + margin, y1 + margin);
      maxZ = Math.max(maxZ, z0 + margin, z1 + margin);
    }
  }

  if (count < capacity * 0.75) {
    matrices = matrices.slice(0, count * 16);
    colors = colors.slice(0, count * 3);
  }
  return {
    count,
    bounds: count ? [minX, minY, minZ, maxX, maxY, maxZ] : null,
    matrices,
    colors,
  };
}
