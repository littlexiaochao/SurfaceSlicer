import * as THREE from 'three';
import { LineMaterial } from 'three/addons/lines/LineMaterial.js';
import { LineSegments2 } from 'three/addons/lines/LineSegments2.js';
import { LineSegmentsGeometry } from 'three/addons/lines/LineSegmentsGeometry.js';
import { createBeadBuilder, createBeadHead, updateBeadHead } from './path_bead.js';
import { createBackgroundPaths } from './path_background.js';
import { ROLE_COLORS } from './path_ribbon.js';

const FILAMENT_MOVES = { prime: 0x3eaf97, retract: 0xcd8d42 };
const COMMAND_NEIGHBORS = 10;
const DEFAULT_NOZZLE_PROFILE = {
  tip_radius: 0.18,
  shoulder_radius: 1.20,
  shoulder_height: 2.4,
  body_height: 4.0,
};
const NOZZLE_UP = new THREE.Vector3(0, 0, 1);
const COLLISION_LABELS = {
  collision: '碰撞已检出',
  clear: '未检出碰撞',
  unknown: '碰撞未检测',
};
const COLLISION_KIND_LABELS = {
  workpiece: '机器人对工件碰撞',
  self: '机器人自碰撞',
  both: '机器人对工件及自身碰撞',
};
const COLLISION_COLORS = {
  workpiece: 0xffc35c,
  self: 0xff6b79,
  both: 0xff9a65,
};
const ROLE_LABELS = {
  outer_wall: '挤出 · 外壁',
  inner_wall: '挤出 · 内壁',
  top_solid: '挤出 · 顶部实心',
  bottom_solid: '挤出 · 底部实心',
  sparse_infill: '挤出 · 稀疏填充',
  travel: '空走',
  blocked_travel: '空走 · 检出碰撞',
  flow_calibration: '预挤出校准',
  prime: '回填',
  retract: '回抽',
};
const STUDIO_MATCAP_SIZE = 96;

function createStudioMatcap() {
  const size = STUDIO_MATCAP_SIZE;
  const data = new Uint8Array(size * size * 4);
  const lightX = -0.32;
  const lightY = 0.38;
  const lightZ = 0.87;
  const fillX = 0.44;
  const fillY = -0.3;
  const fillZ = 0.85;
  for (let y = 0; y < size; y += 1) {
    const ny = ((y + 0.5) / size) * 2 - 1;
    for (let x = 0; x < size; x += 1) {
      const nx = ((x + 0.5) / size) * 2 - 1;
      const radiusSquared = Math.min(1, nx * nx + ny * ny);
      const nz = Math.sqrt(Math.max(0, 1 - radiusSquared));
      const key = Math.max(0, nx * lightX + ny * lightY + nz * lightZ);
      const fill = Math.max(0, nx * fillX + ny * fillY + nz * fillZ);
      const highlight = 0.14 * key ** 10;
      const fillGlow = 0.04 * fill ** 3;
      const rim = 0.04 * (1 - nz) ** 2;
      const shade = Math.min(
        1,
        0.55 + 0.28 * key + 0.12 * fill + highlight + fillGlow + rim,
      );
      const value = Math.round(shade * 255);
      const offset = (y * size + x) * 4;
      data[offset] = value;
      data[offset + 1] = value;
      data[offset + 2] = value;
      data[offset + 3] = 255;
    }
  }
  const texture = new THREE.DataTexture(
    data,
    size,
    size,
    THREE.RGBAFormat,
  );
  texture.minFilter = THREE.LinearFilter;
  texture.magFilter = THREE.LinearFilter;
  texture.generateMipmaps = false;
  texture.needsUpdate = true;
  return texture;
}

const STUDIO_MATCAP = createStudioMatcap();

const coordinateFormat = new Intl.NumberFormat('en-US', {
  useGrouping: false,
  minimumFractionDigits: 5,
  maximumFractionDigits: 5,
});
const extrusionFormat = new Intl.NumberFormat('en-US', {
  useGrouping: false,
  minimumFractionDigits: 5,
  maximumFractionDigits: 5,
  signDisplay: 'exceptZero',
});
const speedFormat = new Intl.NumberFormat('zh-CN', { useGrouping: false, maximumFractionDigits: 3 });

function countCompleted(commandIndices, index) {
  let first = 0;
  let last = commandIndices.length;
  while (first < last) {
    const middle = Math.floor((first + last) / 2);
    if (commandIndices[middle] <= index) first = middle + 1;
    else last = middle;
  }
  return first;
}

function travelCollision(path, segment) {
  if (segment === null) return null;
  if (path.segment_collision) return path.segment_collision[segment] ?? null;
  const blocked = path.blocked_vertical_legs;
  if (blocked?.length) {
    const lastSegment = path.points.length / 3 - 2;
    if ((segment === 0 && blocked.includes('departure'))
        || (segment === lastSegment && blocked.includes('arrival'))) return true;
  }
  return null;
}

function collisionAt(path, segment, point, commandIndex = null, robotCollisions = null) {
  const centerline = travelCollision(path, segment);
  const body = path.node_collision?.[point] ?? null;
  const rawTilt = path.toolhead_tilt_deg?.[point] ?? path.surface_tilt_deg?.[point];
  const rawExcess = path.node_collision_excess_deg?.[point];
  const rawClearance = path.collision_clearance_angle_deg;
  const tilt = Number.isFinite(rawTilt) ? rawTilt : null;
  const excess = Number.isFinite(rawExcess) ? rawExcess : null;
  const clearance = Number.isFinite(rawClearance) ? rawClearance : null;
  const robot = commandIndex === null ? null : robotCollisions?.get(commandIndex) ?? null;
  const workpiece = centerline === true || body === true || robot?.types?.includes('workpiece') === true;
  const self = robot?.types ? robot.types.includes('self') : Boolean(robot);
  const state = workpiece || self ? 'collision'
    : centerline === false || body === false ? 'clear' : 'unknown';
  const kind = workpiece && self ? 'both' : self ? 'self' : workpiece ? 'workpiece' : 'none';
  const details = [];
  if (centerline !== null) details.push(`空走中心线${centerline ? '与层面相交' : '未检出相交'}`);
  if (body !== null) {
    if (body && tilt !== null && clearance !== null && excess !== null) {
      details.push(
        `节点法线与工具头轴线夹角 ${tilt.toFixed(2)}°，工具头避让角 ${clearance.toFixed(2)}°，`
        + `超出 ${excess.toFixed(2)}°`,
      );
    } else if (body) {
      details.push(excess !== null
        ? `节点法线与工具头轴线夹角超过碰撞阈值，超出 ${excess.toFixed(2)}°`
        : '节点法线与工具头轴线夹角超过碰撞阈值');
    } else {
      details.push('节点法线与工具头轴线夹角未超过碰撞阈值');
    }
  }
  if (self) {
    if (robot.label) details.push(robot.label);
    if (Array.isArray(robot.details)) details.push(...robot.details);
  }
  const baseLabel = COLLISION_KIND_LABELS[kind] ?? COLLISION_LABELS[state];
  const excessLabel = workpiece && excess !== null && excess > 0
    ? `${kind === 'both' ? ' · 工件超出' : ' · 超出'} ${excess.toFixed(2)}°`
    : '';
  return {
    state,
    kind,
    label: `${baseLabel}${excessLabel}`,
    detail: details.join('，') || '此位置没有碰撞检测结果',
    tilt,
    excess,
    clearance,
  };
}

function nozzleGeometry(profile) {
  const { tip_radius, shoulder_radius, shoulder_height, body_height } = profile;
  const section = [[0, 0], [tip_radius, 0], [shoulder_radius, shoulder_height],
    [shoulder_radius, body_height], [0, body_height]];
  const geometry = new THREE.LatheGeometry(section.map(([radius, height]) =>
    new THREE.Vector2(radius, height)), 8);
  geometry.rotateX(Math.PI / 2);
  return geometry;
}

export function createPathPreview(readout = null) {
  const group = new THREE.Group();
  group.visible = false;
  const background = createBackgroundPaths({ matcap: STUDIO_MATCAP });
  group.add(background.group);
  const roles = new Map();
  for (const [role, color] of Object.entries(ROLE_COLORS)) {
    const travel = role === 'travel' || role === 'blocked_travel';
    const line = new LineSegments2(new LineSegmentsGeometry(), new LineMaterial({
      color,
      worldUnits: !travel,
      linewidth: travel ? 1.15 : 0.08,
      opacity: travel ? 0.50 : 0.8,
      transparent: true,
      depthWrite: false,
      toneMapped: false,
      dashed: !travel,
      dashSize: 0.18,
      gapSize: 0.09,
    }));
    line.name = travel ? `path-${role}` : `path-unresolved:${role}`;
    line.renderOrder = travel ? 20 : 22;
    line.visible = false;
    group.add(line);
    const entry = { line, lineCommands: [] };
    if (!travel) {
      const material = new THREE.MeshMatcapMaterial({
        color,
        matcap: STUDIO_MATCAP,
        side: THREE.DoubleSide,
        toneMapped: false,
      });
      const bead = new THREE.Mesh(new THREE.BufferGeometry(), material);
      const head = new THREE.Mesh(createBeadHead(), material);
      const tail = new THREE.Mesh(createBeadHead(true), material);
      bead.name = `path-bead:${role}`;
      bead.visible = head.visible = tail.visible = false;
      bead.castShadow = head.castShadow = tail.castShadow = false;
      bead.receiveShadow = head.receiveShadow = tail.receiveShadow = false;
      group.add(bead, head, tail);
      Object.assign(entry, { bead, head, tail, beadCommands: [], sections: [] });
    }
    roles.set(role, entry);
  }

  const layerLabel = readout?.querySelector('[data-command-layer]');
  const collisionStatus = readout?.querySelector('[data-command-collision]');
  const commandList = readout?.querySelector('[data-command-list]');
  const commandScroll = readout?.querySelector('[data-command-scroll]');
  const commandRows = [];
  let emptyRow;
  if (commandList) {
    const document = commandList.ownerDocument;
    for (let i = 0; i < 2 * COMMAND_NEIGHBORS + 1; i++) {
      const row = commandList.insertRow();
      const number = document.createElement('th');
      number.scope = 'row';
      row.append(number);
      const cells = [number, ...Array.from({ length: 7 }, () => row.insertCell())];
      commandRows.push({ row, cells });
      row.hidden = true;
    }
    emptyRow = commandList.insertRow();
    const cell = emptyRow.insertCell();
    cell.colSpan = 8;
    cell.className = 'path-command-empty';
    cell.textContent = '本层没有路径指令';
  }
  const marker = new THREE.Mesh(nozzleGeometry(DEFAULT_NOZZLE_PROFILE), new THREE.MeshStandardMaterial({
    color: 0xffffff,
    roughness: 0.48,
    flatShading: true,
    depthTest: false,
    depthWrite: false,
    transparent: true,
    toneMapped: false,
  }));
  marker.name = 'path-nozzle';
  marker.visible = false;
  marker.renderOrder = 30;
  group.add(marker);
  const normal = new THREE.Vector3();

  let commandCount = 0;
  let commandPaths = [];
  let commandEnds = [];
  let startsAtFirstPoint = false;
  let selectedIndex = null;
  let activeRow = null;
  let robotCollisions = new Map();
  let scrollFrame;
  if (commandScroll) new ResizeObserver(centerCommand).observe(commandScroll);

  function setLayer(layer, { includeIncoming = false } = {}) {
    commandCount = 0;
    commandPaths = [];
    commandEnds = [];
    robotCollisions = new Map();
    const buffers = new Map();
    for (const [role, record] of roles) {
      record.lineCommands = [];
      if (record.bead) {
        record.beadCommands = [];
        record.sections = [];
      }
      buffers.set(role, { positions: [], builder: record.bead ? createBeadBuilder() : null });
    }

    if (layerLabel) layerLabel.textContent = layer ? `第 ${layer.layer} 层` : '';
    for (const path of layer?.paths ?? []) {
      const { role, points, closed, from_layer } = path;
      if (role === 'travel' && from_layer < layer.layer && !includeIncoming) continue;
      const record = roles.get(role);
      const pointCount = points.length / 3;
      const segmentCount = record ? pointCount - Number(!closed) : Number(Object.hasOwn(FILAMENT_MOVES, role));
      if (segmentCount <= 0 || pointCount < 1) continue;
      if (record) {
        const { builder } = buffers.get(role);
        const sections = builder?.appendPath(path);
        for (let segment = 0; segment < segmentCount; segment += 1) {
          if (sections?.[segment]) {
            record.beadCommands.push(commandCount + segment);
            record.sections.push(sections[segment]);
            continue;
          }
          const i = segment * 3;
          const j = (i + 3) % points.length;
          if (points[i] === points[j] && points[i + 1] === points[j + 1] && points[i + 2] === points[j + 2]) {
            continue;
          }
          const displayRole = role === 'travel'
            && (travelCollision(path, segment) === true || path.node_collision?.[j / 3] === true)
            ? 'blocked_travel' : role;
          const { positions } = buffers.get(displayRole);
          positions.push(points[i], points[i + 1], points[i + 2], points[j], points[j + 1], points[j + 2]);
          roles.get(displayRole).lineCommands.push(commandCount + segment);
        }
      }
      commandCount += segmentCount;
      commandPaths.push(path);
      commandEnds.push(commandCount - 1);
    }
    startsAtFirstPoint = commandPaths.length > 0 && roles.has(commandPaths[0].role);

    for (const [role, { line, bead, head, tail }] of roles) {
      const { positions, builder } = buffers.get(role);
      line.geometry.dispose();
      line.geometry = new LineSegmentsGeometry();
      if (positions.length) {
        line.geometry.setPositions(new Float32Array(positions));
        if (line.material.dashed) line.computeLineDistances();
      }
      line.visible = false;
      if (bead) {
        bead.geometry.dispose();
        bead.geometry = builder.finish();
        bead.visible = head.visible = tail.visible = false;
        head.userData.ring = tail.userData.ring = null;
      }
    }
    marker.visible = false;
    if (collisionStatus) {
      collisionStatus.hidden = !commandCount;
      collisionStatus.dataset.state = 'unknown';
      collisionStatus.textContent = COLLISION_LABELS.unknown;
      collisionStatus.removeAttribute('title');
    }
    selectedIndex = null;
    activeRow = null;
    if (emptyRow) emptyRow.hidden = commandCount > 0;
    for (const { row } of commandRows) {
      row.hidden = true;
      row.removeAttribute('aria-current');
    }
  }

  function load(result) {
    const width = result?.settings?.line_width_mm ?? 0.42;
    for (const { line, bead } of roles.values()) {
      if (bead) line.material.linewidth = Math.min(width * 0.2, 0.12);
    }
    marker.geometry.dispose();
    marker.geometry = nozzleGeometry({ ...DEFAULT_NOZZLE_PROFILE, ...result?.commands?.nozzle_profile_mm });
    background.clear();
    setLayer();
  }

  function commandAt(index) {
    const activePath = countCompleted(commandEnds, index - 1);
    const path = commandPaths[activePath];
    const { points, segment_filament_mm: filament, layer_thickness_mm: thickness, speed_mm_s: speed } = path;
    const segment = index - (commandEnds[activePath - 1] ?? -1) - 1;
    const target = ((segment + 1) * 3) % points.length;
    const extrusion = filament?.[segment] ?? (path.role === 'travel' ? 0 : null);
    const collision = collisionAt(path, segment, target / 3, index, robotCollisions);
    const role = path.role === 'travel' && collision.state === 'collision' ? 'blocked_travel' : path.role;
    const label = ROLE_LABELS[role];
    return { role, label, collision, normal: path.surface_normals?.slice(target, target + 3),
      x: points[target], y: points[target + 1], z: points[target + 2],
      thickness: thickness?.[target / 3] ?? null, extrusion, speed };
  }

  function centerCommand() {
    if (!activeRow) {
      commandScroll.scrollTop = 0;
      return;
    }
    if (!commandScroll.clientHeight || commandScroll.scrollHeight <= commandScroll.clientHeight) return;
    const panel = commandScroll.getBoundingClientRect();
    const row = activeRow.getBoundingClientRect();
    commandScroll.scrollTop += row.top - panel.top - (panel.height - row.height) / 2;
  }

  function showCommandWindow(index) {
    const first = Math.max(0, index - COMMAND_NEIGHBORS);
    const end = Math.min(commandCount, index + COMMAND_NEIGHBORS + 1);
    activeRow = null;
    for (let i = 0; i < commandRows.length; i++) {
      const { row, cells } = commandRows[i];
      const position = first + i;
      row.hidden = position >= end;
      if (row.hidden) {
        row.removeAttribute('aria-current');
        continue;
      }
      const { role, label, x, y, z, thickness, extrusion, speed, collision } = commandAt(position);
      row.dataset.role = role;
      row.dataset.collision = collision.state;
      row.dataset.collisionKind = collision.kind;
      if (position === index) {
        row.setAttribute('aria-current', 'step');
        activeRow = row;
      } else {
        row.removeAttribute('aria-current');
      }
      cells[0].textContent = position + 1;
      const caption = label.replace(/^挤出 · /, '');
      const collisionCaption = collision.kind === 'both' ? '工件+自碰撞'
        : collision.kind === 'self' ? '自碰撞'
          : collision.kind === 'workpiece' ? '工件碰撞' : '碰撞';
      cells[1].textContent = collision.state === 'collision' && role !== 'blocked_travel'
        ? `${caption} · ${collisionCaption}` : caption;
      cells[1].title = `${label}，${collision.detail}`;
      for (const [i, value] of [x, y, z, thickness].entries()) {
        const cell = cells[i + 2];
        cell.textContent = Number.isFinite(value)
          ? coordinateFormat.format(Math.abs(value) < 0.000005 ? 0 : value) : '—';
        cell.title = cell.textContent;
      }
      cells[6].textContent = Number.isFinite(extrusion) ? extrusionFormat.format(extrusion) : '—';
      cells[6].title = cells[6].textContent;
      cells[7].textContent = Number.isFinite(speed) ? speedFormat.format(speed) : '—';
      cells[7].title = Number.isFinite(speed) ? `${cells[7].textContent} mm/s` : '';
    }

    if (commandScroll && scrollFrame === undefined) {
      scrollFrame = requestAnimationFrame(() => {
        scrollFrame = undefined;
        centerCommand();
      });
    }
  }

  function commandAtStep(step) {
    if (!commandCount) return null;
    const start = -Number(startsAtFirstPoint);
    const index = THREE.MathUtils.clamp(start + Math.round(step), start, commandCount - 1);
    if (index >= 0) return { ...commandAt(index), index };
    const firstPath = commandPaths[0];
    const firstPoint = firstPath.points;
    return { index, role: 'start', label: '路径起点', x: firstPoint[0], y: firstPoint[1], z: firstPoint[2],
      collision: collisionAt(firstPath, null, 0), normal: firstPath.surface_normals?.slice(0, 3) };
  }

  function setProgress(step, showMarker = true) {
    const command = commandAtStep(step);
    if (!command) return null;
    const { index, role, x, y, z } = command;
    for (const { line, lineCommands, bead, head, tail, beadCommands, sections } of roles.values()) {
      const count = countCompleted(lineCommands, index);
      line.geometry.instanceCount = count;
      line.visible = count > 0;
      if (bead) {
        const section = sections[countCompleted(beadCommands, index) - 1];
        bead.geometry.setDrawRange(0, section?.end ?? 0);
        bead.visible = Boolean(section);
        updateMovingCap(head, bead, section?.head ?? null);
        updateMovingCap(tail, bead, section?.tail ?? null);
      }
    }
    marker.position.set(x, y, z);
    if (command.normal) normal.fromArray(command.normal);
    if (!command.normal || !Number.isFinite(normal.lengthSq()) || normal.lengthSq() < 1e-12) {
      normal.copy(NOZZLE_UP);
    } else {
      normal.normalize();
    }
    marker.quaternion.setFromUnitVectors(NOZZLE_UP, normal);
    marker.material.color.setHex(command.collision.state === 'collision'
      ? COLLISION_COLORS[command.collision.kind] ?? ROLE_COLORS.blocked_travel
      : FILAMENT_MOVES[role] ?? (role === 'travel' || role === 'flow_calibration' ? ROLE_COLORS[role] : 0xffffff));
    marker.visible = showMarker;
    if (index !== selectedIndex) {
      selectedIndex = index;
      if (commandList) showCommandWindow(index);
      if (collisionStatus) {
        collisionStatus.dataset.state = command.collision.state;
        collisionStatus.dataset.kind = command.collision.kind;
        collisionStatus.textContent = command.collision.state === 'collision'
          ? command.collision.label : COLLISION_LABELS[command.collision.state];
        collisionStatus.title = command.collision.detail;
      }
    }
    return command;
  }

  function updateMovingCap(cap, bead, ring) {
    cap.visible = ring !== null;
    if (cap.visible && cap.userData.ring !== ring) {
      updateBeadHead(cap.geometry, bead.geometry, ring);
      cap.userData.ring = ring;
    }
  }

  function setRobotCollisions(events) {
    robotCollisions = new Map((events ?? []).map((event) => [event.command_index, event]));
    selectedIndex = null;
    if (collisionStatus) collisionStatus.removeAttribute('title');
  }

  function workpieceCollisionEvents() {
    const offset = Number(startsAtFirstPoint);
    const events = [];
    for (let index = 0; index < commandCount; index += 1) {
      const collision = commandAt(index).collision;
      if (collision.kind !== 'workpiece' && collision.kind !== 'both') continue;
      events.push({
        order: events.length + 1,
        command_index: index,
        step: index + offset,
        types: ['workpiece'],
        label: collision.label,
        details: [collision.detail],
      });
    }
    return events;
  }

  return {
    group, load, setLayer, setProgress, commandAtStep,
    setRobotCollisions, workpieceCollisionEvents,
    setBackgroundLayer: background.setLayer,
    hasBackgroundLayer: background.hasLayer,
    pruneBackground: background.prune,
    commitBackground: background.commit,
    clearBackground: background.clear,
    setBackgroundGray: background.setGray,
    get commandCount() { return commandCount; },
    get stepCount() { return commandCount + Number(startsAtFirstPoint); },
  };
}
