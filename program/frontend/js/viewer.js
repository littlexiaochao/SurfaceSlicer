import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { LineMaterial } from 'three/addons/lines/LineMaterial.js';
import { LineSegments2 } from 'three/addons/lines/LineSegments2.js';
import { LineSegmentsGeometry } from 'three/addons/lines/LineSegmentsGeometry.js';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';
import { mergeVertices } from 'three/addons/utils/BufferGeometryUtils.js';
import { createPathPreview } from './path_preview.js';
import { ROLE_COLORS } from './path_ribbon.js';
import { PathLayerWorkerPool } from './path_worker_pool.js';
import { createModelTransformGumball } from './model_gumball.js';

const viewport = document.querySelector('#viewport');
const tabImport = document.querySelector('#tab-import');
const tabSlice = document.querySelector('#tab-slice');
const tabExport = document.querySelector('#tab-export');
const panelImport = document.querySelector('#panel-import');
const panelSlice = document.querySelector('#panel-slice');
const panelExport = document.querySelector('#panel-export');
const canvas = document.querySelector('#model-canvas');
const modelTransformHint = document.querySelector('#model-transform-hint');
const modelTransformEditor = document.querySelector('#model-transform-editor');
const message = document.querySelector('#loading');
const messageText = document.querySelector('#loading-text');
const orientation = document.querySelector('#orientation');
const wireframeButton = document.querySelector('#wireframe');
const tetraWireframeButton = document.querySelector('#tetra-wireframe');
const overhangLinesButton = document.querySelector('#overhang-lines');
const ghostModelButton = document.querySelector('#ghost-model');
const gridButton = document.querySelector('#grid');
const thermalForm = document.querySelector('#thermal-form');
const thermalStatus = document.querySelector('#thermal-status');
const thermalLegend = document.querySelector('#thermal-legend');
const legendTitle = document.querySelector('#legend-title');
const displayThermal = document.querySelector('#display-thermal');
const displayModel = document.querySelector('#display-model');
const displayLayers = document.querySelector('#display-layers');
const displayPaths = document.querySelector('#display-paths');
const pathForm = document.querySelector('#path-form');
const firstLayerSpeedInput = document.querySelector('#first-layer-speed');
const printSpeedInput = document.querySelector('#print-speed');
const travelSpeedInput = document.querySelector('#travel-speed');
const printDevice = document.querySelector('#print-device');
const robotControls = document.querySelector('#robot-controls');
const robotPlay = document.querySelector('#robot-play');
const robotPlaySpeed = document.querySelector('#robot-play-speed');
const robotPlayMode = document.querySelector('#robot-play-mode');
const robotStatus = document.querySelector('#robot-status');
const robotJoints = document.querySelector('#robot-joints');
const krlSettingsDialog = document.querySelector('#krl-settings-dialog');
const openKrlSettingsButton = document.querySelector('#open-krl-settings');
const cancelKrlSettingsButton = document.querySelector('#cancel-krl-settings');
const krlSettingsForm = document.querySelector('#krl-settings-form');
const printSettingsDialog = document.querySelector('#print-settings-dialog');
const openPrintSettingsButton = document.querySelector('#open-print-settings');
const cancelPrintSettingsButton = document.querySelector('#cancel-print-settings');
const advancedPrintForm = document.querySelector('#advanced-print-form');
const flowCalibrationSpeedInput = advancedPrintForm.elements.namedItem('flow_calibration_speed_mm_s');
const generatePathsButton = document.querySelector('#generate-paths');
const pathStatus = document.querySelector('#path-status');
const infillPattern = document.querySelector('#infill-pattern');
const infillAngle = document.querySelector('#infill-angle');
const infillAngleOption = document.querySelector('#infill-angle-option');
const pathProgressControl = document.querySelector('#path-progress-control');
const pathLayerProgress = document.querySelector('#path-layer-progress');
const pathProgress = document.querySelector('#path-progress');
const pathProgressValue = document.querySelector('#path-progress-value');
const robotJobTimeline = document.querySelector('#robot-job-timeline');
const robotJobProgress = document.querySelector('#robot-job-progress');
const robotJobProgressValue = document.querySelector('#robot-job-progress-value');
const robotStageButtons = Array.from(robotJobTimeline.querySelectorAll('[data-robot-stage]'));
const pathCommand = document.querySelector('#path-command');
const pathCommandToggle = document.querySelector('#path-command-toggle');
const pathCommandToggleLabel = pathCommandToggle.querySelector('.path-command-toggle-label');
const pathOverview = document.querySelector('#path-overview');
const pathLegend = document.querySelector('#path-legend');
const pathTime = document.querySelector('#path-time');
const calibrationLegend = pathLegend.querySelector('[data-path-role="flow_calibration"]');
for (const item of pathLegend.querySelectorAll('[data-path-role]')) {
  const value = ROLE_COLORS[item.dataset.pathRole];
  if (value !== undefined) {
    item.style.setProperty('--path-color', `#${value.toString(16).padStart(6, '0')}`);
  }
}
const slicingProgress = document.querySelector('#slicing-progress');
const slicingProgressBar = document.querySelector('#slicing-progress-bar');
const slicingProgressValue = document.querySelector('#slicing-progress-value');
const slicingProgressStage = document.querySelector('#slicing-progress-stage');
const collisionReport = document.querySelector('#collision-report');
const collisionReportTitle = document.querySelector('#collision-report-title');
const motionReportTab = document.querySelector('#motion-report-tab');
const collisionReportCount = document.querySelector('#collision-report-count');
const collisionReportStatus = document.querySelector('#collision-report-status');
const motionReportNotice = document.querySelector('#motion-report-notice');
const collisionReportProgress = document.querySelector('#collision-report-progress');
const collisionReportList = document.querySelector('#collision-report-list');
const motionOptimizePanel = document.querySelector('#motion-optimize-panel');
const motionOptimizeCount = document.querySelector('#motion-optimize-count');
const motionOptimizeButton = document.querySelector('#motion-optimize-button');
const motionOptimizeCancel = document.querySelector('#motion-optimize-cancel');
const motionOptimizeStatus = document.querySelector('#motion-optimize-status');
const modelModeMenu = document.querySelector('#model-mode-menu');
const layerControl = document.querySelector('#layer-control');
const layerMin = document.querySelector('#layer-min');
const layerMax = document.querySelector('#layer-max');
const layerMinValue = document.querySelector('#layer-min-value');
const layerMaxValue = document.querySelector('#layer-max-value');
const layerMinLabel = document.querySelector('#layer-min-label');
const layerMaxLabel = document.querySelector('#layer-max-label');
const layerStatus = document.querySelector('#layer-status');
const layerAnchorMark = document.querySelector('#layer-anchor-mark');
const importFile = document.querySelector('#import-file');
const importStatus = document.querySelector('#import-status');
const exampleSolid = document.querySelector('#example-solid');
const exampleOpen = document.querySelector('#example-open');
const exportRange = document.querySelector('#export-range');
const exportRangeField = document.querySelector('#export-range-field');
const exportKind = document.querySelector('#export-kind');
const krlExportOption = exportKind.querySelector('option[value="krl"]');
const exportSummary = document.querySelector('#export-summary');
const exportField = document.querySelector('#export-field');
const exportStatus = document.querySelector('#export-status');
const heightInput = document.querySelector('#heat-height');
const firstLayerHeightInput = document.querySelector('#first-layer-height');
const spacingInput = document.querySelector('#slice-spacing');
const overhangThresholdInput = document.querySelector('#overhang-threshold');
const strengthInput = document.querySelector('#height-strength');
const strengthValue = document.querySelector('#height-strength-value');
const computeFieldButton = document.querySelector('#compute-field');
const shellSection = document.querySelector('#shell-section');
const thicknessInput = document.querySelector('#shell-thickness');
const shellStatus = document.querySelector('#shell-status');
const tetraSection = document.querySelector('#tetra-section');
const tetrahedralizeButton = document.querySelector('#tetrahedralize');
const meshSize = document.querySelector('#mesh-size');
const meshRecommendation = document.querySelector('#mesh-recommendation');
const meshQuality = document.querySelector('#mesh-quality');
const tetraStatus = document.querySelector('#tetra-status');
const tetraStats = document.querySelectorAll('[data-tetra-stat]');
const vertexCountLabel = document.querySelector('#vertex-count-label');
const overhangReport = document.querySelector('#overhang-report');
const overhangReportCount = document.querySelector('#overhang-report-count');
const overhangReportStatus = document.querySelector('#overhang-report-status');
const overhangReportDetails = document.querySelector('#overhang-report-details');
const overhangReportList = document.querySelector('#overhang-report-list');
const overhangColorRamp = document.querySelector('#overhang-color-ramp');
const overhangColorThreshold = document.querySelector('#overhang-color-threshold');
const themeToggle = document.querySelector('#theme-toggle');

const THEME_STORAGE_KEY = 'slicer-theme';
const ADVANCED_PRINT_SETTINGS_STORAGE_KEY = 'slicer-advanced-print-settings';
const KRL_SETTINGS_STORAGE_KEY = 'slicer-krl-settings';

function applyTheme(theme) {
  const light = theme === 'light';
  document.documentElement.dataset.theme = light ? 'light' : 'dark';
  themeToggle.setAttribute('aria-checked', String(light));
  themeToggle.setAttribute('aria-label', light ? '切换深色主题' : '切换浅色主题');
}

const initialTheme = document.documentElement.dataset.theme === 'light' ? 'light' : 'dark';
applyTheme(initialTheme);
themeToggle.addEventListener('click', () => {
  const next = document.documentElement.dataset.theme === 'light' ? 'dark' : 'light';
  applyTheme(next);
  try {
    localStorage.setItem(THEME_STORAGE_KEY, next);
  } catch {}
});

const RAMP_SIZE = 257;
const MAX_PIXEL_RATIO = 2.0;
const MAX_MODEL_TRANSFORM_HISTORY = 100;
const HEAT_RAMP_COLORS = [0x263d95, 0x267aba, 0x36c8bb, 0xf3d66c, 0xe85945];
const DISPLAY_BUTTONS = { heat: displayThermal, model: displayModel, layers: displayLayers, paths: displayPaths };
const MODEL_TRANSFORM_HINT = '点击模型显示操作轴 · 底面自动贴合 XY 平面';

const views = new Map([
  [document.querySelector('#view-home'), new THREE.Vector3(0.53, -1.45, 0.37)],
  // Offset slightly toward -Y so +Y stays up in the XY view at the orbit pole.
  [document.querySelector('#view-front'), new THREE.Vector3(0, -0.000001, 1)],
  [document.querySelector('#view-top'), new THREE.Vector3(0, -1, 0)],
]);

const axes = [
  [orientation.querySelector('.axis-x'), new THREE.Vector3(1, 0, 0)],
  [orientation.querySelector('.axis-y'), new THREE.Vector3(0, 1, 0)],
  [orientation.querySelector('.axis-z'), new THREE.Vector3(0, 0, 1)],
];

const tabs = [
  ['import', tabImport, panelImport],
  ['slice', tabSlice, panelSlice],
  ['export', tabExport, panelExport],
];

function selectTab(name) {
  for (const [key, tab, panel] of tabs) {
    const selected = key === name;
    tab.setAttribute('aria-selected', String(selected));
    tab.tabIndex = selected ? 0 : -1;
    panel.hidden = !selected;
  }
}

function showError(text, error) {
  messageText.textContent = text;
  message.setAttribute('role', 'alert');
  message.hidden = false;
  viewport.setAttribute('aria-busy', 'false');
  console.error(error);
}

const numberFormat = new Intl.NumberFormat('zh-CN');
const levelFormat = new Intl.NumberFormat('zh-CN', { maximumFractionDigits: 4 });
const platformDivisions = 20;
const PATH_EXPORT_FORMATS = {
  toolpath: { key: 'gcode', label: 'G-code', extension: '.gcode' },
  krl: { key: 'krl', label: 'KRL', extension: '.src' },
};
const DEVICE_SPEED_DEFAULTS = {
  printer: {
    firstLayer: 50,
    print: 200,
    travel: 500,
    flowCalibration: 50,
    playback: 200,
  },
  kuka: {
    firstLayer: 30,
    print: 30,
    travel: 300,
    flowCalibration: 30,
    playback: 30,
  },
};
const PATH_RENDER_SETTING_KEYS = [
  'retraction_length_mm',
  'travel_clearance_mm',
  'filament_diameter_mm',
  'cooling_fan_pct',
  'first_layer_fan_enabled',
  'first_layer_speed_mm_s',
  'print_speed_mm_s',
  'travel_speed_mm_s',
  'first_layer_nozzle_temperature_c',
  'nozzle_temperature_c',
  'first_layer_bed_temperature_c',
  'bed_temperature_c',
  'extrusion_multiplier',
  'flow_calibration_speed_mm_s',
  'flow_calibration_extrusion_multiplier',
];

function readAdvancedPrintSettings() {
  return Object.fromEntries(Array.from(advancedPrintForm.querySelectorAll('input[name]'), (input) => [
    input.name,
    input.type === 'checkbox' ? input.checked : input.valueAsNumber,
  ]));
}

function readKrlSettings() {
  const settings = {};
  for (const field of krlSettingsForm.querySelectorAll('[name]')) {
    if (field.type === 'number') settings[field.name] = field.valueAsNumber;
    else if (field.hasAttribute('data-boolean')) settings[field.name] = field.value === 'true';
    else settings[field.name] = field.value;
  }
  return settings;
}

function restoreStoredFormSettings(form, storageKey) {
  let stored;
  try {
    stored = JSON.parse(localStorage.getItem(storageKey) ?? 'null');
  } catch {
    return;
  }
  if (!stored || typeof stored !== 'object' || Array.isArray(stored)) return;

  for (const field of form.querySelectorAll('[name]')) {
    if (!Object.prototype.hasOwnProperty.call(stored, field.name)) continue;
    const value = stored[field.name];
    const previous = field.type === 'checkbox' ? field.checked : field.value;
    let accepted = false;
    if (field.type === 'checkbox') {
      if (typeof value === 'boolean') {
        field.checked = value;
        accepted = true;
      }
    } else if (field.type === 'number') {
      if (typeof value === 'number' && Number.isFinite(value)) {
        field.value = String(value);
        accepted = true;
      }
    } else if (field.hasAttribute('data-boolean')) {
      if (typeof value === 'boolean') {
        field.value = String(value);
        accepted = true;
      }
    } else if (typeof value === 'string') {
      field.value = value;
      accepted = field.value === value;
    }
    if (!accepted || !field.checkValidity()) {
      if (field.type === 'checkbox') field.checked = previous;
      else field.value = previous;
    }
  }
}

function storeFormSettings(storageKey, settings) {
  try {
    localStorage.setItem(storageKey, JSON.stringify(settings));
  } catch {}
}

const SIMULATION_ONLY_KRL_SETTING_KEYS = new Set([
  'joint_jump_threshold_deg',
  'a4_a6_reversal_threshold_deg',
]);

function machineKrlSettings(settings = krlSettings) {
  return Object.fromEntries(
    Object.entries(settings).filter(([key]) => !SIMULATION_ONLY_KRL_SETTING_KEYS.has(key)),
  );
}

function layerKindLabel(kind) {
  if (kind === 'anchor') return '加热边界';
  return kind === 'planar' ? '水平高度' : '混合场值';
}

function showTetraStats(grid) {
  const quality = grid?.quality;
  const spacing = quality?.interior_spacing_median_mm;
  const count = grid
    ? (grid.tetrahedron_count ?? (grid.tetrahedra ? grid.tetrahedra.length / 4 : 0))
    : 0;
  document.querySelector('#tetra-count').textContent = grid ? numberFormat.format(count) : '—';
  document.querySelector('#interior-count').textContent = quality ? numberFormat.format(quality.interior_vertex_count) : '—';
  document.querySelector('#tetra-quality').textContent = quality ? quality.mean_ratio_median.toFixed(3) : '—';
  document.querySelector('#interior-spacing').textContent = spacing === undefined ? '—' : `${spacing.toFixed(2)} mm`;
  meshQuality.textContent = quality ? quality.mean_ratio_median.toFixed(3) : '—';
  for (const row of tetraStats) row.hidden = !grid;
}

function showModelStats(model, kindLabel, { retopologized = false } = {}) {
  document.querySelector('#file-name').textContent = model.filename;
  const filePath = document.querySelector('#file-path');
  filePath.textContent = model.url ? '' : `input/${model.filename}`;
  filePath.hidden = Boolean(model.url);
  document.querySelector('#mesh-kind').textContent = kindLabel ?? (model.isOpen ? '开放模型' : '实体模型');
  const vertexValue = document.querySelector('#vertex-count');
  vertexValue.textContent = numberFormat.format(model.vertexCount);
  if (model.originalVertexCount === undefined) {
    vertexValue.removeAttribute('title');
  } else {
    vertexValue.title = `去重前 ${numberFormat.format(model.originalVertexCount)}`;
  }
  document.querySelector('#triangle-count').textContent = numberFormat.format(model.triangleCount);
  vertexCountLabel.textContent = retopologized ? '顶点（重拓扑后）' : '顶点（去重后）';

  const size = model.bounds.getSize(new THREE.Vector3());
  for (const axis of ['x', 'y', 'z']) {
    document.querySelector(`#extent-${axis}`).textContent = size[axis].toFixed(2);
  }
}

function createIndexedGeometry(data) {
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute('position', new THREE.Float32BufferAttribute(data.positions, 3));
  geometry.setIndex(data.triangles);
  return geometry;
}

function applyCavityShading(geometry, strength = 0.68) {
  const position = geometry.getAttribute('position');
  const normal = geometry.getAttribute('normal');
  const index = geometry.getIndex();
  if (!position || !normal || !index) return;

  const count = position.count;
  const sumX = new Float64Array(count);
  const sumY = new Float64Array(count);
  const sumZ = new Float64Array(count);
  const distanceSum = new Float64Array(count);
  const samples = new Uint32Array(count);

  for (let i = 0; i < index.count; i += 3) {
    const a = index.getX(i);
    const b = index.getX(i + 1);
    const c = index.getX(i + 2);
    const ax = position.getX(a), ay = position.getY(a), az = position.getZ(a);
    const bx = position.getX(b), by = position.getY(b), bz = position.getZ(b);
    const cx = position.getX(c), cy = position.getY(c), cz = position.getZ(c);

    sumX[a] += bx + cx;
    sumY[a] += by + cy;
    sumZ[a] += bz + cz;
    distanceSum[a] += Math.hypot(bx - ax, by - ay, bz - az)
      + Math.hypot(cx - ax, cy - ay, cz - az);
    samples[a] += 2;

    sumX[b] += ax + cx;
    sumY[b] += ay + cy;
    sumZ[b] += az + cz;
    distanceSum[b] += Math.hypot(ax - bx, ay - by, az - bz)
      + Math.hypot(cx - bx, cy - by, cz - bz);
    samples[b] += 2;

    sumX[c] += ax + bx;
    sumY[c] += ay + by;
    sumZ[c] += az + bz;
    distanceSum[c] += Math.hypot(ax - cx, ay - cy, az - cz)
      + Math.hypot(bx - cx, by - cy, bz - cz);
    samples[c] += 2;
  }

  const colors = new Float32Array(count * 3);
  for (let i = 0; i < count; i++) {
    if (!samples[i]) {
      colors.fill(1, i * 3, i * 3 + 3);
      continue;
    }
    const inverse = 1 / samples[i];
    const lx = sumX[i] * inverse - position.getX(i);
    const ly = sumY[i] * inverse - position.getY(i);
    const lz = sumZ[i] * inverse - position.getZ(i);
    const averageEdge = distanceSum[i] * inverse;
    const curvature = (
      lx * normal.getX(i)
      + ly * normal.getY(i)
      + lz * normal.getZ(i)
    ) / Math.max(averageEdge, 1e-9);
    const cavity = THREE.MathUtils.clamp(curvature * 3.4, 0, 1);
    const shade = 1 - cavity * strength;
    colors[i * 3] = shade;
    colors[i * 3 + 1] = shade;
    colors[i * 3 + 2] = shade;
  }
  geometry.setAttribute('color', new THREE.Float32BufferAttribute(colors, 3));
}

function createIndexedModel(data, material, filename = data.filename) {
  const geometry = createIndexedGeometry(data);
  geometry.computeVertexNormals();
  applyCavityShading(geometry);
  const object = new THREE.Mesh(geometry, material);
  object.castShadow = true;
  object.receiveShadow = true;
  return {
    id: data.model_id,
    filename,
    url: null,
    isOpen: Boolean(data.is_open),
    object,
    vertexCount: data.positions.length / 3,
    originalVertexCount: data.original_vertex_count,
    triangleCount: data.triangles.length / 3,
    bounds: new THREE.Box3().setFromObject(object),
  };
}

function createHeatRamp() {
  const pixels = new Uint8Array(RAMP_SIZE * 4);
  for (let i = 0; i < RAMP_SIZE; i++) {
    const position = i * (HEAT_RAMP_COLORS.length - 1) / (RAMP_SIZE - 1);
    const stop = Math.min(Math.floor(position), HEAT_RAMP_COLORS.length - 2);
    const fraction = position - stop;
    for (let channel = 0; channel < 3; channel++) {
      const shift = (2 - channel) * 8;
      const from = (HEAT_RAMP_COLORS[stop] >> shift) & 255;
      const to = (HEAT_RAMP_COLORS[stop + 1] >> shift) & 255;
      pixels[4 * i + channel] = Math.round(THREE.MathUtils.lerp(from, to, fraction));
    }
    pixels[4 * i + 3] = 255;
  }

  const texture = new THREE.DataTexture(pixels, RAMP_SIZE, 1);
  texture.colorSpace = THREE.SRGBColorSpace;
  texture.minFilter = THREE.LinearFilter;
  texture.magFilter = THREE.LinearFilter;
  texture.needsUpdate = true;
  return texture;
}

function createTetraWireframe(wireframe) {
  const points = wireframe?.positions ?? [];
  const edges = wireframe?.edges ?? [];
  const positions = new Float32Array(edges.length * 3);
  for (let i = 0; i < edges.length; i++) {
    const source = edges[i] * 3;
    positions[i * 3] = points[source];
    positions[i * 3 + 1] = points[source + 1];
    positions[i * 3 + 2] = points[source + 2];
  }
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3));
  geometry.computeBoundingSphere();
  const lines = new THREE.LineSegments(geometry, new THREE.LineBasicMaterial({
    color: 0xa8d8ff,
    opacity: 0.6,
    transparent: true,
    depthTest: false,
    depthWrite: false,
    toneMapped: false,
  }));
  lines.renderOrder = 12;
  return lines;
}

function createSurfaceWireframeGeometry(source) {
  const position = source.getAttribute('position');
  const index = source.getIndex();
  const seen = new Set();
  const vertexCount = position.count;
  const edges = [];
  const addEdge = (first, second) => {
    if (first === second) return;
    const a = Math.min(first, second);
    const b = Math.max(first, second);
    const key = a * vertexCount + b;
    if (seen.has(key)) return;
    seen.add(key);
    edges.push(a, b);
  };
  if (index) {
    for (let i = 0; i < index.count; i += 3) {
      const a = index.getX(i);
      const b = index.getX(i + 1);
      const c = index.getX(i + 2);
      addEdge(a, b);
      addEdge(b, c);
      addEdge(c, a);
    }
  } else {
    for (let i = 0; i < vertexCount; i += 3) {
      addEdge(i, i + 1);
      addEdge(i + 1, i + 2);
      addEdge(i + 2, i);
    }
  }
  const positions = new Float32Array(edges.length * 3);
  for (let i = 0; i < edges.length; i++) {
    const vertex = edges[i];
    positions[i * 3] = position.getX(vertex);
    positions[i * 3 + 1] = position.getY(vertex);
    positions[i * 3 + 2] = position.getZ(vertex);
  }
  const geometry = new THREE.BufferGeometry();
  geometry.setAttribute('position', new THREE.Float32BufferAttribute(positions, 3));
  geometry.computeBoundingSphere();
  return geometry;
}

function createOverhangColorLut(thresholdDeg) {
  const low = new THREE.Color(0x38d6c5).toArray();
  const threshold = new THREE.Color(0xffd166).toArray();
  const high = new THREE.Color(0xff4d5e).toArray();
  const lut = new Float32Array(181 * 3);
  const limit = THREE.MathUtils.clamp(Number(thresholdDeg) || 0, 0, 90);
  const mix = (left, right, fraction) => {
    const t = THREE.MathUtils.clamp(fraction, 0, 1);
    const smooth = t * t * (3 - 2 * t);
    return [
      left[0] + (right[0] - left[0]) * smooth,
      left[1] + (right[1] - left[1]) * smooth,
      left[2] + (right[2] - left[2]) * smooth,
    ];
  };
  for (let index = 0; index <= 180; index += 1) {
    const angle = index / 2;
    let color;
    if (limit <= 0) {
      color = mix(threshold, high, angle / 90);
    } else if (angle <= limit) {
      color = mix(low, threshold, angle / limit);
    } else {
      color = mix(threshold, high, (angle - limit) / (90 - limit));
    }
    lut.set(color, index * 3);
  }
  return lut;
}

function createOverhangOutlineGeometry(outline, report, colorLut) {
  const points = outline?.outline_positions ?? [];
  const angles = outline?.outline_angles_deg ?? [];
  const perEdge = Math.max(2, Number(report?.outline_samples_per_edge) || 3);
  const edgeCount = Math.floor(angles.length / perEdge);
  if (edgeCount < 1) return null;
  const segmentsPerEdge = perEdge - 1;
  const positions = new Float32Array(edgeCount * segmentsPerEdge * 6);
  const colors = new Float32Array(edgeCount * segmentsPerEdge * 6);
  let offset = 0;
  const writeColor = (angle, target, targetOffset) => {
    const lutIndex = THREE.MathUtils.clamp(Math.round(angle * 2), 0, 180) * 3;
    target[targetOffset] = colorLut[lutIndex];
    target[targetOffset + 1] = colorLut[lutIndex + 1];
    target[targetOffset + 2] = colorLut[lutIndex + 2];
  };
  for (let edge = 0; edge < edgeCount; edge += 1) {
    for (let sample = 0; sample < segmentsPerEdge; sample += 1) {
      const first = edge * perEdge + sample;
      const second = first + 1;
      positions[offset] = points[first * 3];
      positions[offset + 1] = points[first * 3 + 1];
      positions[offset + 2] = points[first * 3 + 2];
      positions[offset + 3] = points[second * 3];
      positions[offset + 4] = points[second * 3 + 1];
      positions[offset + 5] = points[second * 3 + 2];
      writeColor(angles[first], colors, offset);
      writeColor(angles[second], colors, offset + 3);
      offset += 6;
    }
  }
  const geometry = new LineSegmentsGeometry();
  geometry.setPositions(positions);
  geometry.setColors(colors);
  return geometry;
}

async function start() {
  let renderer;
  try {
    renderer = new THREE.WebGLRenderer({
      canvas,
      antialias: true,
      alpha: true,
      powerPreference: 'high-performance',
    });
    renderer.shadowMap.enabled = true;
    renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    renderer.shadowMap.autoUpdate = false;
  } catch (error) {
    showError('此浏览器无法启动 WebGL 2。', error);
    return;
  }

  const projectionTarget = new THREE.WebGLRenderTarget(1, 1, {
    minFilter: THREE.LinearFilter,
    magFilter: THREE.LinearFilter,
    depthBuffer: true,
  });
  projectionTarget.texture.colorSpace = THREE.SRGBColorSpace;
  const projectionDepthTexture = new THREE.DepthTexture(1, 1);
  projectionTarget.depthTexture = projectionDepthTexture;
  const projectionState = {
    map: { value: projectionTarget.texture },
    depthMap: { value: projectionDepthTexture },
    resolution: { value: new THREE.Vector2(1, 1) },
    strength: { value: 0.32 },
    enabled: { value: 0 },
  };
  const projectionBufferSize = new THREE.Vector2();
  const projectionClearColor = new THREE.Color();

  function attachProjection(targetMaterial) {
    targetMaterial.onBeforeCompile = (shader) => {
      shader.uniforms.projectionMap = projectionState.map;
      shader.uniforms.projectionDepthMap = projectionState.depthMap;
      shader.uniforms.projectionResolution = projectionState.resolution;
      shader.uniforms.projectionStrength = projectionState.strength;
      shader.uniforms.projectionEnabled = projectionState.enabled;
      shader.fragmentShader = shader.fragmentShader
        .replace(
          '#include <common>',
          `#include <common>
uniform sampler2D projectionMap;
uniform sampler2D projectionDepthMap;
uniform vec2 projectionResolution;
uniform float projectionStrength;
uniform float projectionEnabled;`,
        )
        .replace(
          '#include <opaque_fragment>',
          `if (projectionEnabled > 0.5) {
  vec2 projectionUv = gl_FragCoord.xy / projectionResolution;
  vec4 projected = texture2D(projectionMap, projectionUv);
  if (projected.a > 0.01) {
    float sourceDepth = texture2D(projectionDepthMap, projectionUv).x;
    float behindSource = step(sourceDepth + 0.00002, gl_FragCoord.z);
    float overlay = projected.a * projectionStrength * behindSource;
    if (overlay > 0.001) {
      outgoingLight = mix(outgoingLight, projected.rgb, overlay);
      diffuseColor.a = max(diffuseColor.a, overlay);
    }
  }
}
#include <opaque_fragment>`,
        );
    };
    targetMaterial.customProgramCacheKey = () => 'projection-overlay';
    targetMaterial.needsUpdate = true;
  }

  const roomEnvironment = new RoomEnvironment();
  const pmrem = new THREE.PMREMGenerator(renderer);
  const environmentMap = pmrem.fromScene(roomEnvironment, 0.04).texture;
  roomEnvironment.dispose();

  const meshDepthOffset = { polygonOffset: true, polygonOffsetFactor: 1, polygonOffsetUnits: 2 };
  const material = new THREE.MeshPhysicalMaterial({
    ...meshDepthOffset,
    color: 0x72cabd,
    metalness: 0.3,
    roughness: 0.5,
    clearcoat: 0.3,
    clearcoatRoughness: 0.26,
    envMap: environmentMap,
    envMapIntensity: 1.0,
    vertexColors: true,
    side: THREE.DoubleSide,
  });
  material.name = 'cad-light-cyan-satin';
  attachProjection(material);
  const ghostMaterial = new THREE.MeshBasicMaterial({
    color: 0x97c4d2,
    opacity: 0.11,
    transparent: true,
    depthWrite: false,
    side: THREE.DoubleSide,
  });
  attachProjection(ghostMaterial);
  const model = new THREE.Group();
  const thermalMaterial = new THREE.MeshBasicMaterial({
    ...meshDepthOffset,
    map: createHeatRamp(),
    side: THREE.DoubleSide,
    toneMapped: false,
  });
  attachProjection(thermalMaterial);
  const thermalMesh = new THREE.Mesh(new THREE.BufferGeometry(), thermalMaterial);
  thermalMesh.visible = false;
  const layerGroup = new THREE.Group();
  layerGroup.visible = false;
  const overhangGroup = new THREE.Group();
  overhangGroup.name = 'overhang-outlines';
  overhangGroup.visible = false;
  const overhangMaterial = new LineMaterial({
    vertexColors: true,
    linewidth: 1.8,
    transparent: true,
    opacity: 0.96,
    depthTest: true,
    depthWrite: false,
    toneMapped: false,
  });
  overhangMaterial.resolution.set(
    Math.max(1, viewport.clientWidth),
    Math.max(1, viewport.clientHeight),
  );
  const pathPreview = createPathPreview(pathCommand);
  const tetraWireframeGroup = new THREE.Group();
  tetraWireframeGroup.visible = false;
  const surfaceWireframeGroup = new THREE.Group();
  surfaceWireframeGroup.visible = false;

  const scene = new THREE.Scene();
  const hemisphere = new THREE.HemisphereLight(0xd8f1ff, 0x4b6470, 0.55);
  hemisphere.position.set(0, 0, 1);
  scene.add(
    model,
    thermalMesh,
    layerGroup,
    overhangGroup,
    pathPreview.group,
    tetraWireframeGroup,
    surfaceWireframeGroup,
    hemisphere,
  );

  const projectionScene = new THREE.Scene();
  const projectionGroup = new THREE.Group();
  projectionScene.add(projectionGroup);
  const projectionSourceMaterial = new THREE.MeshBasicMaterial({
    color: 0xa8f3e4,
    side: THREE.DoubleSide,
    toneMapped: false,
  });

  const bounds = new THREE.Box3();
  const size = bounds.getSize(new THREE.Vector3());
  const center = bounds.getCenter(new THREE.Vector3());
  let radius = 1;
  const key = new THREE.DirectionalLight(0xe3f8ff, 1.9);
  const fill = new THREE.DirectionalLight(0x72acc8, 0.35);
  key.castShadow = true;
  key.shadow.mapSize.set(1024, 1024);
  key.shadow.bias = -0.0004;
  key.shadow.radius = 3;
  key.shadow.camera.up.set(0, 0, 1);
  scene.add(key, key.target, fill, fill.target);

  const grid = new THREE.GridHelper(1, platformDivisions, 0x35545d, 0x253740);
  grid.rotation.x = Math.PI / 2;
  grid.material.transparent = true;
  grid.material.opacity = 0.65;
  const positiveXColor = new THREE.Color(0xef5350).toArray();
  const positiveYColor = new THREE.Color(0x42b660).toArray();
  // Grid-local -Z becomes world +Y after the platform rotation.
  const gridAxesGeometry = new LineSegmentsGeometry()
    .setPositions([0, 0.001, 0, 0.5, 0.001, 0, 0, 0.001, 0, 0, 0.001, -0.5])
    .setColors([...positiveXColor, ...positiveXColor, ...positiveYColor, ...positiveYColor]);
  const gridAxes = new LineSegments2(gridAxesGeometry, new LineMaterial({
    linewidth: 2,
    vertexColors: true,
    transparent: true,
    depthWrite: false,
    toneMapped: false,
  }));
  gridAxes.name = 'platform-positive-axes';
  gridAxes.renderOrder = 1;
  grid.add(gridAxes);
  const gridDimensions = new THREE.Mesh(new THREE.PlaneGeometry(1, 1), new THREE.MeshBasicMaterial({
    transparent: true,
    depthWrite: false,
    toneMapped: false,
  }));
  gridDimensions.name = 'platform-dimensions';
  gridDimensions.rotation.x = -Math.PI / 2;
  gridDimensions.visible = false;
  gridDimensions.renderOrder = 1;
  grid.add(gridDimensions);
  const calibrationGuide = new LineSegments2(new LineSegmentsGeometry(), new LineMaterial({
    color: ROLE_COLORS.flow_calibration,
    linewidth: 3,
    depthWrite: false,
    toneMapped: false,
  }));
  calibrationGuide.name = 'flow-calibration-guide';
  calibrationGuide.visible = false;
  calibrationGuide.renderOrder = 24;
  const calibrationBounds = new THREE.Box3();
  scene.add(grid, calibrationGuide);

  renderer.toneMapping = THREE.ACESFilmicToneMapping;
  renderer.toneMappingExposure = 0.98;
  const camera = new THREE.PerspectiveCamera(38, 1, radius * 0.005, radius * 40);
  camera.up.set(0, 0, 1);
  const controls = new OrbitControls(camera, canvas);
  controls.minDistance = radius * 0.09;
  controls.maxDistance = radius * 18;
  controls.listenToKeyEvents(canvas);

  const inverseRotation = new THREE.Quaternion();
  const axisPosition = new THREE.Vector3();
  const corner = new THREE.Vector3();
  const axisCenter = 36;
  const axisRadius = 24;
  let activeView = views.keys().next().value;
  let applyingView = false;
  let solveRequest;
  let previewRequest;
  let importRequest;
  let shellPreviewTimer;
  let heatField;
  let sliceRunId;
  let pathRequest;
  let pathResult;
  let exportPending = false;
  restoreStoredFormSettings(advancedPrintForm, ADVANCED_PRINT_SETTINGS_STORAGE_KEY);
  restoreStoredFormSettings(krlSettingsForm, KRL_SETTINGS_STORAGE_KEY);
  let advancedPrintSettings = readAdvancedPrintSettings();
  let krlSettings = readKrlSettings();
  let pathLayerRequest;
  let collisionScanRequest;
  let collisionProgressPoll;
  let motionOptimizeRequest;
  let motionOptimizeJobId;
  let motionOptimizeState = 'idle';
  let motionOptimizeMessage = '';
  let collisionScanResult;
  let collisionScanState = 'idle';
  let collisionScanError = '';
  let collisionScanProgress = { percent: 0, stage: '准备检查', state: 'idle' };
  let collisionScanEvents = [];
  let collisionScanLayers = new Map();
  let collisionScanEventMap = new Map();
  let collisionScanMotion = null;
  let collisionScanMotionEvents = [];
  let collisionScanMotionEventMap = new Map();
  let collisionReportTab = 'collision';
  let collisionReportAutoHidden = false;
  let collisionReportHideTimer;
  let openCollisionLayers = new Set();
  let pathCollisionEvents = [];
  let robotJobCollisionEvents = [];
  let pathBackgroundRequest;
  let pathWorkerPool;
  let pathProgressActive = false;
  let loadedPathLayer;
  let loadedPathPayload;
  let pathProgressPoll;
  let robot;
  let robotLoad;
  let robotModule;
  let robotPoseRequest;
  let robotPlayback;
  let robotSeed;
  let robotJob;
  let robotJobRequest;
  let robotLayerRange;
  let activeCollisionEvent = null;
  let robotPlaySpeedUserEdited = false;
  let slicingProgressHideTimer;
  let renderFrame;
  let pathsDirty = false;
  let activeModel;
  let modelGumball;
  let modelTransformBusy = false;
  let modelTransformPreviewState;
  let modelTransformHistory = [];
  let modelTransformRedo = [];
  let platformWorldOrigin = null;
  let platformWorldGridZ = 0;
  let sliceRunOffset = [0, 0, 0];
  let shellPreview;
  let shellPreviewModel;
  let meshSizeUserEdited = false;
  let sliceItems = [];
  let displayMode = 'model';
  let shellConfirmed = false;
  let previousLayerCount = 0;
  let rangeFrame;
  let liveUpdateTimer;
  let surfaceWireframeEnabled = false;
  let tetraWireframeEnabled = false;
  let overhangLinesVisible = true;
  let ghostModelVisible = false;
  let retopologyModel;
  let surfaceWireframeSource;
  let cameraInteracting = false;

  modelGumball = createModelTransformGumball({
    scene,
    camera,
    canvas,
    editorRoot: modelTransformEditor,
    getBounds: currentDisplayBounds,
    onPreview: previewModelTransform,
    onCommit: commitModelTransform,
    onInteractionChange: (active) => {
      controls.enabled = !active;
    },
  });

  function renderProjectionMask() {
    const drawingSize = renderer.getDrawingBufferSize(projectionBufferSize);
    if (projectionTarget.width !== drawingSize.x || projectionTarget.height !== drawingSize.y) {
      projectionTarget.setSize(drawingSize.x, drawingSize.y);
      projectionDepthTexture.image.width = drawingSize.x;
      projectionDepthTexture.image.height = drawingSize.y;
      projectionDepthTexture.needsUpdate = true;
    }
    projectionState.resolution.value.copy(drawingSize);
    const previousTarget = renderer.getRenderTarget();
    const previousAutoClear = renderer.autoClear;
    renderer.getClearColor(projectionClearColor);
    const previousClearAlpha = renderer.getClearAlpha();
    renderer.setRenderTarget(projectionTarget);
    renderer.setClearColor(0x000000, 0);
    renderer.autoClear = true;
    renderer.render(projectionScene, camera);
    renderer.setRenderTarget(previousTarget);
    renderer.autoClear = previousAutoClear;
    renderer.setClearColor(projectionClearColor, previousClearAlpha);
  }

  function render() {
    const hasProjectionSource = sliceItems.some(({ projectionMesh }) => projectionMesh?.visible);
    const tetraOnly = tetraWireframeEnabled && tetraWireframeGroup.children.length > 0;
    const projectionActive = !tetraOnly
      && hasProjectionSource
      && (displayMode === 'model' || displayMode === 'layers');
    projectionState.enabled.value = projectionActive ? 1 : 0;
    if (projectionActive) renderProjectionMask();
    modelGumball?.update();
    renderer.setRenderTarget(null);
    renderer.shadowMap.needsUpdate = !cameraInteracting;
    renderer.render(scene, camera);
    inverseRotation.copy(camera.quaternion).invert();

    for (const [label, axis] of axes) {
      axisPosition.copy(axis).applyQuaternion(inverseRotation);
      const x = axisPosition.x * axisRadius;
      const y = -axisPosition.y * axisRadius;
      label.style.left = `${axisCenter + x}px`;
      label.style.top = `${axisCenter + y}px`;
      label.style.zIndex = String(Math.round((axisPosition.z + 1) * 10));
      label.style.setProperty('--axis-angle', `${Math.atan2(-y, -x)}rad`);
      label.style.setProperty('--axis-length', `${Math.hypot(x, y)}px`);
    }
  }

  function scheduleRender() {
    if (renderFrame !== undefined) return;
    renderFrame = requestAnimationFrame(() => {
      renderFrame = undefined;
      render();
    });
  }

  function setPathCommandCollapsed(collapsed) {
    const next = Boolean(collapsed);
    pathCommand.dataset.collapsed = String(next);
    pathCommandToggle.setAttribute('aria-expanded', String(!next));
    pathCommandToggle.setAttribute(
      'aria-label',
      next ? '展开路径指令' : '收起路径指令',
    );
    pathCommandToggle.title = next ? '展开路径指令' : '收起路径指令';
    pathCommandToggleLabel.textContent = next ? '展开' : '收起';
  }

  function displayedModelDescriptor() {
    return retopologyModel ?? shellPreviewModel ?? activeModel;
  }

  function currentDisplayBounds() {
    return displayedModelDescriptor()?.bounds;
  }

  function modelTransformTargets() {
    return [
      model,
      thermalMesh,
      layerGroup,
      overhangGroup,
      pathPreview.group,
      tetraWireframeGroup,
      surfaceWireframeGroup,
      calibrationGuide,
      projectionGroup,
    ];
  }

  function isIdentityMatrix(matrix) {
    const values = matrix.elements;
    const identity = [
      1, 0, 0, 0,
      0, 1, 0, 0,
      0, 0, 1, 0,
      0, 0, 0, 1,
    ];
    return values.every((value, index) => Math.abs(value - identity[index]) < 1e-9);
  }

  function restoreModelTransformPreview() {
    if (!modelTransformPreviewState) return;
    for (const entry of modelTransformPreviewState) {
      entry.object.matrix.copy(entry.matrix);
      entry.object.matrixAutoUpdate = entry.autoUpdate;
      entry.object.matrixWorldNeedsUpdate = true;
    }
    modelTransformPreviewState = undefined;
    scene.updateMatrixWorld(true);
    scheduleRender();
  }

  function previewModelTransform(matrix) {
    if (isIdentityMatrix(matrix)) {
      restoreModelTransformPreview();
      return;
    }
    if (!modelTransformPreviewState) {
      modelTransformPreviewState = modelTransformTargets().map((object) => ({
        object,
        matrix: object.matrix.clone(),
        autoUpdate: object.matrixAutoUpdate,
      }));
    }
    for (const entry of modelTransformPreviewState) {
      entry.object.matrixAutoUpdate = false;
      entry.object.matrix.copy(matrix).multiply(entry.matrix);
      entry.object.matrixWorldNeedsUpdate = true;
    }
    scheduleRender();
  }

  function rowMajorMatrix(matrix) {
    const values = matrix.elements;
    return [
      values[0], values[4], values[8], values[12],
      values[1], values[5], values[9], values[13],
      values[2], values[6], values[10], values[14],
      values[3], values[7], values[11], values[15],
    ];
  }

  function transformOperationFromMatrix(matrix) {
    const values = matrix.elements;
    const identityLinear = Math.abs(values[0] - 1) < 1e-8
      && Math.abs(values[1]) < 1e-8
      && Math.abs(values[2]) < 1e-8
      && Math.abs(values[4]) < 1e-8
      && Math.abs(values[5] - 1) < 1e-8
      && Math.abs(values[6]) < 1e-8
      && Math.abs(values[8]) < 1e-8
      && Math.abs(values[9]) < 1e-8
      && Math.abs(values[10] - 1) < 1e-8;
    return {
      kind: 'history',
      axis: null,
      uniform: false,
      translation: identityLinear
        ? [values[12], values[13], values[14]]
        : null,
      matrix: matrix.clone(),
    };
  }

  function resetModelTransformHistory() {
    modelTransformHistory = [];
    modelTransformRedo = [];
  }

  function rebuildDescriptorGeometry(descriptor, data) {
    const geometry = createIndexedGeometry(data);
    geometry.computeVertexNormals();
    applyCavityShading(geometry);
    descriptor.object.geometry.dispose();
    descriptor.object.geometry = geometry;
    descriptor.vertexCount = data.positions.length / 3;
    descriptor.triangleCount = data.triangles.length / 3;
    descriptor.object.updateWorldMatrix(true, false);
    descriptor.bounds.setFromObject(descriptor.object);
  }

  function translateDescriptorGeometry(descriptor, delta) {
    descriptor.object.geometry.translate(delta[0], delta[1], delta[2]);
    descriptor.object.updateWorldMatrix(true, false);
    descriptor.bounds.setFromObject(descriptor.object);
  }

  function translateFlatCoordinates(values, delta) {
    if (!Array.isArray(values) || values.length % 3 !== 0) return;
    for (let index = 0; index < values.length; index += 3) {
      values[index] += delta[0];
      values[index + 1] += delta[1];
      values[index + 2] += delta[2];
    }
  }

  function translateHeatFieldCoordinates(delta) {
    if (!heatField) return;
    for (const layer of heatField.isosurfaces ?? []) {
      translateFlatCoordinates(layer.positions, delta);
    }
    if (Number.isFinite(heatField.base_z_mm)) {
      heatField.base_z_mm += delta[2];
    }
  }

  function shiftDerivedFieldVisuals(delta) {
    for (const object of [
      thermalMesh,
      layerGroup,
      overhangGroup,
      tetraWireframeGroup,
      surfaceWireframeGroup,
      calibrationGuide,
      projectionGroup,
    ]) {
      object.position.add(new THREE.Vector3(...delta));
    }
  }

  function resetDerivedFieldVisualOffsets() {
    for (const object of [
      thermalMesh,
      layerGroup,
      overhangGroup,
      tetraWireframeGroup,
      surfaceWireframeGroup,
      calibrationGuide,
      projectionGroup,
    ]) {
      object.position.set(0, 0, 0);
    }
  }

  async function commitModelTransform(operation, historyMode = 'push') {
    if (!activeModel) return false;
    if (modelTransformBusy) {
      restoreModelTransformPreview();
      return false;
    }
    modelTransformBusy = true;
    modelGumball?.setBusy(true);
    previewModelTransform(operation.matrix);
    solveRequest?.abort();
    previewRequest?.abort();
    pathRequest?.abort();
    pathRequest = undefined;
    cancelRobotMotion();
    resetCollisionScanState();
    cancelScheduledLiveUpdate();
    cancelScheduledShellPreview();
    const modelId = activeModel.id;
    try {
      const query = new URLSearchParams({ model_id: modelId });
      const response = await fetch(`/api/model-transform?${query}`, {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({
          matrix: rowMajorMatrix(operation.matrix),
          snap_to_xy: true,
        }),
      });
      const data = await response.json();
      if (!response.ok) throw new Error(data.error || `HTTP ${response.status}`);
      if (!activeModel || activeModel.id !== modelId) return false;

      restoreModelTransformPreview();
      const translation = operation.translation;
      const delta = translation ?? [0, 0, 0];
      const shell = shellPreviewModel;
      const retopology = retopologyModel;
      if (translation) {
        if (shell) translateDescriptorGeometry(shell, delta);
        if (retopology) translateDescriptorGeometry(retopology, delta);
      }
      rebuildDescriptorGeometry(activeModel, data);
      activeModel.id = data.model_id;
      activeModel.isOpen = Boolean(data.is_open);
      if (shell) shell.id = data.model_id;
      if (retopology) retopology.id = data.model_id;
      surfaceWireframeSource = undefined;

      if (translation && heatField) {
        modelTransformHint.textContent = '模型已平移 · 混合场已同步';
        translateHeatFieldCoordinates(delta);
        shiftDerivedFieldVisuals(delta);
        sliceRunOffset = sliceRunOffset.map((value, index) => value + delta[index]);
        discardPaths('模型已平移，混合场已复用；请重新生成打印路径。');
        const display = displayedModelDescriptor();
        setModelBounds(display.bounds, false);
        showModelStats(display);
        refreshSurfaceWireframe();
        modelGumball?.refresh();
        scheduleRender();
      } else if (translation) {
        modelTransformHint.textContent = '模型已平移 · 请继续切片';
        discardPaths('模型已平移，请继续切片或生成打印路径。');
        const display = displayedModelDescriptor();
        setModelBounds(display.bounds, false);
        showModelStats(display);
        modelGumball?.refresh();
        scheduleRender();
      } else {
        modelTransformHint.textContent = '模型旋转或缩放已应用 · 请重新计算混合场';
        clearRetopologyModel({ restoreInfo: false });
        clearShellPreview();
        clearResults();
        sliceRunOffset = [0, 0, 0];
        setModelBounds(activeModel.bounds, false);
        showModelStats(activeModel);
        syncSliceControls();
        showDisplay('model');
        thermalStatus.dataset.state = 'pending';
        thermalStatus.textContent = '模型旋转或缩放已更新，请重新计算混合场。';
        if (activeModel.isOpen) scheduleShellPreview(0);
        modelGumball?.refresh();
        scheduleRender();
      }
      if (historyMode === 'push') {
        modelTransformHistory.push({ matrix: operation.matrix.clone() });
        if (modelTransformHistory.length > MAX_MODEL_TRANSFORM_HISTORY) {
          modelTransformHistory.shift();
        }
        modelTransformRedo = [];
      }
      return true;
    } catch (error) {
      restoreModelTransformPreview();
      importStatus.dataset.state = 'error';
      importStatus.textContent = `模型变换失败。${error.message}`;
      modelGumball?.refresh();
      scheduleRender();
      return false;
    } finally {
      modelTransformBusy = false;
      modelGumball?.setBusy(false);
      syncPathControls();
      updateExportSummary();
    }
  }

  async function undoModelTransform() {
    if (modelTransformBusy || !modelTransformHistory.length) return;
    const entry = modelTransformHistory.pop();
    const inverse = entry.matrix.clone().invert();
    const applied = await commitModelTransform(
      transformOperationFromMatrix(inverse),
      'none',
    );
    if (!applied) {
      modelTransformHistory.push(entry);
      return;
    }
    modelTransformRedo.push(entry);
    modelTransformHint.textContent = '已撤销上一项模型变换';
    scheduleRender();
  }

  async function redoModelTransform() {
    if (modelTransformBusy || !modelTransformRedo.length) return;
    const entry = modelTransformRedo.pop();
    const applied = await commitModelTransform(
      transformOperationFromMatrix(entry.matrix.clone()),
      'none',
    );
    if (!applied) {
      modelTransformRedo.push(entry);
      return;
    }
    modelTransformHistory.push(entry);
    modelTransformHint.textContent = '已重做模型变换';
    scheduleRender();
  }

  function selectView(button) {
    activeView = button;
    for (const viewButton of views.keys()) {
      viewButton.setAttribute('aria-pressed', String(viewButton === button));
    }
  }

  function setModelBounds(nextBounds, refit) {
    bounds.copy(nextBounds);
    bounds.getSize(size);
    bounds.getCenter(center);
    radius = bounds.getBoundingSphere(new THREE.Sphere()).radius;
    if (refit || !platformWorldOrigin) {
      platformWorldOrigin = [
        center.x,
        center.y,
        bounds.isEmpty() ? 0 : bounds.min.z,
      ];
      platformWorldGridZ = (bounds.isEmpty() ? 0 : bounds.min.z)
        - Math.max(size.x, size.y, size.z) * 0.005;
    }
    key.position.set(-0.8, -2.15, 1.7).multiplyScalar(radius).add(center);
    fill.position.set(1.15, 1.4, 0.5).multiplyScalar(radius).add(center);
    key.target.position.copy(center);
    fill.target.position.copy(center);
    key.shadow.normalBias = radius * 0.012;
    const shadowExtent = radius * 1.65;
    key.shadow.camera.left = -shadowExtent;
    key.shadow.camera.right = shadowExtent;
    key.shadow.camera.top = shadowExtent;
    key.shadow.camera.bottom = -shadowExtent;
    key.shadow.camera.near = Math.max(radius * 0.1, 0.01);
    key.shadow.camera.far = radius * 7;
    key.shadow.camera.updateProjectionMatrix();
    camera.near = radius * 0.005;
    controls.minDistance = radius * 0.09;
    updatePrintPlatform();
    if (refit) fitView(activeView ?? views.keys().next().value);
  }

  function updateGridDimensions() {
    const { x: width, z: depth } = grid.scale;
    const text = `${levelFormat.format(width)}x${levelFormat.format(depth)}`;
    const color = document.documentElement.dataset.theme === 'light' ? '#35545d' : '#a8c1cb';
    const material = gridDimensions.material;
    const label = `${text}:${color}`;
    if (gridDimensions.userData.label !== label) {
      const image = document.createElement('canvas');
      const context = image.getContext('2d');
      const font = '600 56px ui-monospace, monospace';
      context.font = font;
      image.width = Math.ceil(context.measureText(text).width) + 12;
      image.height = 72;
      context.font = font;
      context.textBaseline = 'middle';
      context.fillStyle = color;
      context.fillText(text, 6, image.height / 2);
      material.map?.dispose();
      material.map = new THREE.CanvasTexture(image);
      material.map.colorSpace = THREE.SRGBColorSpace;
      material.map.anisotropy = Math.min(8, renderer.capabilities.getMaxAnisotropy());
      material.needsUpdate = true;
      gridDimensions.userData.label = label;
    }
    const aspect = material.map.image.width / material.map.image.height;
    const height = Math.min(width * 0.8 / aspect, Math.min(width, depth) * 0.07);
    const relativeWidth = height * aspect / width;
    const relativeHeight = height / depth;
    // The grid's local -Z is the far edge in the default view.
    gridDimensions.scale.set(relativeWidth, relativeHeight, 1);
    gridDimensions.position.set(-0.475 + relativeWidth / 2, 0.001, -0.475 + relativeHeight / 2);
    gridDimensions.visible = true;
  }

  function updatePrintPlatform() {
    const { bed_width_mm: width, bed_depth_mm: depth } = advancedPrintSettings;
    const origin = platformWorldOrigin ?? [
      center.x,
      center.y,
      bounds.isEmpty() ? 0 : bounds.min.z,
    ];
    grid.scale.set(width, 1, depth);
    grid.position.set(origin[0], origin[1], platformWorldGridZ);
    updateGridDimensions();
    const bedRadius = Math.hypot(grid.scale.x, grid.scale.z) / 2;
    const robotViewDistance = robotMode() ? 6000 : 0;
    controls.maxDistance = Math.max(radius * 18, bedRadius * 8, robotViewDistance);
    camera.far = Math.max(radius * 40, bedRadius * 12, robotViewDistance * 2);
    camera.updateProjectionMatrix();
    robot?.setPlatformOrigin(robotPlatformOrigin());
  }

  function fitView(button) {
    const includeCalibration = displayMode === 'paths' && !calibrationBounds.isEmpty();
    let framedBounds = includeCalibration ? bounds.clone().union(calibrationBounds) : bounds;
    if (robot?.group.visible) framedBounds = framedBounds.clone().union(robot.bounds());
    const target = robot?.group.visible ? framedBounds.getCenter(new THREE.Vector3()) : center;
    const direction = button ? views.get(button).clone() : camera.position.clone().sub(controls.target);
    direction.normalize();
    camera.position.copy(target).add(direction);
    camera.lookAt(target);
    inverseRotation.copy(camera.quaternion).invert();

    const vertical = Math.tan(THREE.MathUtils.degToRad(camera.fov / 2));
    const horizontal = vertical * camera.aspect;
    const margin = 1.2;
    let distance = radius;

    for (const x of [framedBounds.min.x, framedBounds.max.x]) {
      for (const y of [framedBounds.min.y, framedBounds.max.y]) {
        for (const z of [framedBounds.min.z, framedBounds.max.z]) {
          corner.set(x, y, z).sub(target).applyQuaternion(inverseRotation);
          const fit = Math.max(Math.abs(corner.x) / horizontal, Math.abs(corner.y) / vertical);
          distance = Math.max(distance, corner.z + margin * fit);
        }
      }
    }

    applyingView = true;
    camera.position.copy(target).addScaledVector(direction, distance);
    controls.target.copy(target);
    controls.update();
    applyingView = false;
    selectView(button);
    render();
  }

  function resize() {
    const { clientWidth: width, clientHeight: height } = viewport;
    if (!width || !height) return;

    renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, MAX_PIXEL_RATIO));
    renderer.setSize(width, height, false);
    camera.aspect = width / height;
    camera.updateProjectionMatrix();
    overhangMaterial.resolution.set(width, height);
    if (activeView) fitView(activeView);
    else render();
  }

  function setCameraInteraction(active) {
    const next = Boolean(active);
    if (next === cameraInteracting) return;
    cameraInteracting = next;
    scheduleRender();
  }

  function clearResults() {
    cancelScheduledLiveUpdate();
    resetDerivedFieldVisualOffsets();
    sliceRunOffset = [0, 0, 0];
    heatField = undefined;
    sliceRunId = undefined;
    discardPaths();
    sliceItems = [];
    ghostModelVisible = false;
    previousLayerCount = 0;
    for (const child of layerGroup.children) {
      child.geometry?.dispose();
      child.userData.sliceMaterial.dispose();
    }
    layerGroup.clear();
    clearOverhangOutlines();
    projectionGroup.clear();
    thermalMesh.geometry.dispose();
    thermalMesh.geometry = new THREE.BufferGeometry();
    displayThermal.disabled = true;
    displayLayers.disabled = true;
    exportField.disabled = true;
    layerControl.hidden = true;
    thermalStatus.dataset.state = '';
    thermalStatus.textContent = '';
    renderOverhangReport(null);
    updateExportSummary();
  }

  function cancelScheduledShellPreview() {
    if (shellPreviewTimer !== undefined) {
      window.clearTimeout(shellPreviewTimer);
      shellPreviewTimer = undefined;
    }
  }

  function clearShellPreview() {
    cancelScheduledShellPreview();
    if (retopologyModel) clearRetopologyModel({ restoreInfo: false });
    if (shellPreview) {
      model.remove(shellPreview);
      shellPreview.geometry.dispose();
      shellPreview = undefined;
    }
    shellPreviewModel = undefined;
    if (activeModel) activeModel.object.visible = true;
    shellConfirmed = false;
    shellStatus.dataset.state = '';
    shellStatus.textContent = '';
    if (activeModel) showModelStats(activeModel);
    showTetraStats();
  }

  function recommendedMeshSize(bounds) {
    const size = bounds.getSize(new THREE.Vector3());
    const span = Math.max(size.x, size.y, size.z);
    const raw = span / 12;
    if (!Number.isFinite(raw) || raw <= 0) return 1;
    const magnitude = 10 ** Math.floor(Math.log10(raw));
    return Math.max(0.01, Math.round(raw / magnitude * 10) / 10 * magnitude);
  }

  function applyRecommendedMeshSize(bounds, force = false) {
    const recommendation = recommendedMeshSize(bounds);
    meshRecommendation.textContent = `推荐 ${levelFormat.format(recommendation)} mm（包围盒最长边 ÷ 12）`;
    if (force || !meshSizeUserEdited || !Number.isFinite(meshSize.valueAsNumber) || meshSize.valueAsNumber <= 0) {
      meshSize.value = String(recommendation);
    }
  }

  function syncShellControls() {
    const openModel = Boolean(activeModel?.isOpen);
    shellSection.hidden = !openModel;
    thicknessInput.disabled = !openModel;
    if (!openModel && (shellPreview || shellPreviewModel)) clearShellPreview();
  }

  function syncTetraControls() {
    const solid = Boolean(activeModel) && (!activeModel.isOpen || shellConfirmed);
    tetraSection.hidden = !solid;
    if (solid) {
      const current = shellPreviewModel ?? activeModel;
      applyRecommendedMeshSize(current.bounds);
    }
    const meshValid = Number.isFinite(meshSize.valueAsNumber) && meshSize.valueAsNumber > 0;
    tetrahedralizeButton.disabled = !solid || !meshValid;
  }

  function canComputeNow() {
    if (!activeModel || !thermalForm.checkValidity()) return false;
    if (!Number.isFinite(firstLayerHeightInput.valueAsNumber) || firstLayerHeightInput.valueAsNumber <= 0) return false;
    if (!Number.isFinite(spacingInput.valueAsNumber) || spacingInput.valueAsNumber <= 0) return false;
    if (!Number.isFinite(meshSize.valueAsNumber) || meshSize.valueAsNumber <= 0) return false;
    if (activeModel.isOpen) {
      const thicknessValid = Number.isFinite(thicknessInput.valueAsNumber) && thicknessInput.valueAsNumber > 0;
      if (!thicknessValid || !shellConfirmed) return false;
    }
    return true;
  }

  function updateComputeEnabled() {
    computeFieldButton.disabled = !canComputeNow();
    syncTetraControls();
  }

  function syncSliceControls() {
    syncShellControls();
    updateComputeEnabled();
  }

  function applyWireframe() {
    const hasTetraWireframe = tetraWireframeGroup.children.length > 0;
    material.wireframe = false;
    thermalMaterial.wireframe = false;
    wireframeButton.setAttribute('aria-pressed', String(surfaceWireframeEnabled));
    wireframeButton.disabled = hasTetraWireframe && tetraWireframeEnabled;
    tetraWireframeButton.disabled = !hasTetraWireframe;
    tetraWireframeButton.setAttribute('aria-pressed', String(tetraWireframeEnabled));
    applySceneVisibility();
  }

  function refreshSurfaceWireframe() {
    let source;
    if (displayMode === 'heat') {
      source = thermalMesh.geometry;
    } else {
      source = (retopologyModel ?? shellPreviewModel ?? activeModel)?.object?.geometry;
    }
    const drawable = Boolean(
      surfaceWireframeEnabled
      && !(tetraWireframeEnabled && tetraWireframeGroup.children.length > 0)
      && (displayMode !== 'layers' || ghostModelVisible)
      && source?.getAttribute('position')?.count
      && (displayMode === 'model' || displayMode === 'heat' || displayMode === 'layers'),
    );
    if (!drawable) {
      surfaceWireframeGroup.visible = false;
      return;
    }
    if (surfaceWireframeSource !== source) {
      for (const child of surfaceWireframeGroup.children) {
        child.geometry.dispose();
        child.material.dispose();
      }
      surfaceWireframeGroup.clear();
      const lines = new THREE.LineSegments(
        createSurfaceWireframeGeometry(source),
        new THREE.LineBasicMaterial({
          color: 0xc7e6ff,
          opacity: 0.4,
          transparent: true,
          depthTest: true,
          depthWrite: false,
          toneMapped: false,
        }),
      );
      lines.renderOrder = 14;
      surfaceWireframeGroup.add(lines);
      surfaceWireframeSource = source;
    }
    surfaceWireframeGroup.visible = true;
  }

  function loadPathOverview(result) {
    const seconds = result?.stats?.estimated_time_s;
    if (Number.isFinite(seconds) && seconds >= 0) {
      const rounded = Math.ceil(seconds);
      const hours = Math.floor(rounded / 3600);
      const minutes = Math.floor(rounded / 60) % 60;
      const parts = [];
      if (hours) parts.push(`${hours} 小时`);
      if (minutes || hours) parts.push(`${minutes} 分`);
      if (!hours) parts.push(`${rounded % 60} 秒`);
      pathTime.textContent = parts.join(' ');
    } else {
      pathTime.textContent = '—';
    }

    const segments = result?.commands?.flow_calibration?.segments_mm ?? [];
    const positions = segments.flatMap((segment) =>
      Array.isArray(segment) && segment.length === 6 && segment.every(Number.isFinite) ? segment : []);
    calibrationBounds.makeEmpty();
    calibrationGuide.position.set(0, 0, 0);
    calibrationGuide.geometry.dispose();
    calibrationGuide.geometry = new LineSegmentsGeometry();
    if (positions.length) {
      calibrationGuide.geometry.setPositions(positions);
      calibrationBounds.copy(calibrationGuide.geometry.boundingBox);
    }
  }

  function robotMode() {
    return printDevice.value === 'kuka';
  }

  function robotPlaybackSpeed() {
    const value = robotPlaySpeed.valueAsNumber;
    if (Number.isFinite(value) && value > 0) return value;
    const defaultSpeed = printSpeedInput.valueAsNumber;
    return Number.isFinite(defaultSpeed) && defaultSpeed > 0 ? defaultSpeed : 200;
  }

  function collisionKind(event) {
    const workpiece = event?.types?.includes('workpiece');
    const self = event?.types?.includes('self');
    return workpiece && self ? 'both' : self ? 'self' : 'workpiece';
  }

  function collisionTypeLabel(event) {
    const kind = collisionKind(event);
    if (kind === 'both') return '机器人对工件及自身碰撞';
    return kind === 'self' ? '机器人自碰撞' : '机器人对工件碰撞';
  }

  function collisionLayer(event, fallbackLayer = undefined) {
    if (Number.isFinite(event?.layer)) return event.layer;
    if (Number.isFinite(fallbackLayer)) return fallbackLayer;
    return loadedPathLayer !== undefined ? loadedPathLayer + 1 : null;
  }

  function collisionEventKey(event, fallbackLayer = undefined) {
    const layer = collisionLayer(event, fallbackLayer);
    const step = Number.isFinite(event?.step) ? event.step : '?';
    return `${layer ?? '?'}:${step}`;
  }

  function collisionLabelForTypes(types) {
    if (types.includes('self') && types.includes('workpiece')) return '机器人对工件及自身碰撞';
    return types.includes('self') ? '机器人自碰撞' : '机器人对工件碰撞';
  }

  function selfViolationDetails(violations) {
    return (violations ?? []).map((violation) => {
      const aboveUpper = violation.angle_deg > violation.upper_deg;
      const limit = aboveUpper ? violation.upper_deg : violation.lower_deg;
      return `${violation.joint} = ${violation.angle_deg.toFixed(1)}°，`
        + `超出${aboveUpper ? '上限' : '下限'} ${limit.toFixed(1)}°`
        + `（超限 ${violation.excess_deg.toFixed(1)}°）。`;
    });
  }

  function clearCollisionReportAutoHide() {
    if (collisionReportHideTimer === undefined) return;
    window.clearTimeout(collisionReportHideTimer);
    collisionReportHideTimer = undefined;
  }

  function cancelCollisionScan() {
    stopCollisionProgressPoll();
    if (!collisionScanRequest) return;
    collisionScanRequest.controller.abort();
    collisionScanRequest = undefined;
  }

  function stopCollisionProgressPoll() {
    const poll = collisionProgressPoll;
    if (!poll) return;
    poll.stopped = true;
    window.clearTimeout(poll.timer);
    poll.controller.abort();
    if (collisionProgressPoll === poll) collisionProgressPoll = undefined;
  }

  function requestToolpathCancel(jobId) {
    if (!jobId) return;
    void fetch('/api/toolpath-cancel', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ job_id: jobId }),
      keepalive: true,
    }).catch(() => {});
  }

  function cancelMotionOptimize() {
    requestToolpathCancel(motionOptimizeJobId);
    motionOptimizeRequest?.abort();
    motionOptimizeRequest = undefined;
    motionOptimizeJobId = undefined;
    motionOptimizeState = 'idle';
    motionOptimizeMessage = '';
  }

  function startCollisionProgressPoll(jobId, onProgress = null) {
    stopCollisionProgressPoll();
    const poll = {
      controller: new AbortController(),
      stopped: false,
      timer: undefined,
    };
    collisionProgressPoll = poll;
    const check = async () => {
      if (poll.stopped) return;
      try {
        const query = new URLSearchParams({ job_id: jobId });
        const response = await fetch(`/api/toolpath-progress?${query}`, {
          signal: poll.controller.signal,
          cache: 'no-store',
        });
        if (poll.stopped) return;
        if (response.ok) {
          const state = await response.json();
          if (poll.stopped) return;
          collisionScanProgress = {
            percent: Number.isFinite(state.percent) ? state.percent : 0,
            stage: state.stage || '正在检查',
            state: state.state || 'running',
          };
          if (onProgress) onProgress(collisionScanProgress);
          else if (collisionScanState === 'checking') renderCollisionReport();
          if (state.state !== 'running') return;
        }
      } catch (error) {
        if (error.name === 'AbortError' || poll.stopped) return;
      }
      if (!poll.stopped) poll.timer = window.setTimeout(check, 100);
    };
    poll.timer = window.setTimeout(check, 60);
  }

  function resetCollisionScanState() {
    cancelCollisionScan();
    cancelMotionOptimize();
    clearCollisionReportAutoHide();
    collisionScanResult = undefined;
    collisionScanState = 'idle';
    collisionScanError = '';
    collisionScanProgress = { percent: 0, stage: '准备检查', state: 'idle' };
    collisionScanEvents = [];
    collisionScanLayers = new Map();
    collisionScanEventMap = new Map();
    collisionScanMotion = null;
    collisionScanMotionEvents = [];
    collisionScanMotionEventMap = new Map();
    collisionReportTab = 'collision';
    collisionReportAutoHidden = false;
    openCollisionLayers = new Set();
    activeCollisionEvent = null;
  }

  function collisionReportSnapshot() {
    if (!pathResult || pathsDirty || pathRequest || displayMode !== 'paths') return null;
    if (collisionScanState === 'error') {
      return {
        state: 'error',
        message: `仿真检查失败：${collisionScanError || '全部层检查未完成'}`,
      };
    }
    if (collisionScanState !== 'ready' || collisionScanResult !== pathResult) {
      return { state: 'checking' };
    }
    if (
      !collisionScanEvents.length
      && !collisionScanMotionEvents.length
      && collisionReportAutoHidden
    ) {
      return null;
    }
    return {
      state: 'ready',
      events: collisionScanEvents,
      motionEvents: collisionScanMotionEvents,
      motion: collisionScanMotion,
    };
  }

  function markActiveCollisionReportItem(event, scroll = false) {
    for (const item of collisionReportList.querySelectorAll('.collision-report-item')) {
      item.removeAttribute('aria-current');
    }
    if (!event || collisionReportList.hidden) return;
    const key = collisionEventKey(event);
    let activeItem = null;
    for (const item of collisionReportList.querySelectorAll('.collision-report-item')) {
      if (item.dataset.eventKey !== key) continue;
      item.setAttribute('aria-current', 'true');
      activeItem = item;
      break;
    }
    if (!activeItem) return;
    const layerGroup = activeItem.closest('.collision-layer');
    if (layerGroup) {
      layerGroup.open = true;
      openCollisionLayers.add(Number(layerGroup.dataset.layer));
    }
    if (!scroll) return;
    const itemBounds = activeItem.getBoundingClientRect();
    const listBounds = collisionReportList.getBoundingClientRect();
    if (itemBounds.top < listBounds.top) {
      collisionReportList.scrollTop -= listBounds.top - itemBounds.top;
    } else if (itemBounds.bottom > listBounds.bottom) {
      collisionReportList.scrollTop += itemBounds.bottom - listBounds.bottom;
    }
  }

  function createCollisionEventItem(event, index) {
    const locations = [];
    if (Number.isFinite(event.command_index) && event.command_index >= 0) {
      locations.push(`指令 ${event.command_index + 1}`);
    } else if (Number.isFinite(event.step)) {
      locations.push(`步骤 ${event.step}`);
    }
    const locationText = locations.join(' · ');
    const typeText = collisionTypeLabel(event);
    const detailParts = [...new Set((event.details ?? [])
      .map((detail) => String(detail).trim().replace(/[。；;]+$/u, ''))
      .filter(Boolean))];
    const detailText = detailParts.length ? `${detailParts.join('；')}。` : '';

    const item = document.createElement('li');
    const button = document.createElement('button');
    button.type = 'button';
    button.className = 'collision-report-item';
    button.dataset.kind = collisionKind(event);
    button.dataset.eventKey = collisionEventKey(event);
    const description = detailText ? `${typeText}：${detailText}` : typeText;
    button.title = description;
    button.setAttribute('aria-label',
      `第 ${index + 1} 处碰撞，${description}${locationText ? `，${locationText}` : ''}，点击定位`);

    const number = document.createElement('span');
    number.className = 'collision-report-number';
    number.setAttribute('aria-hidden', 'true');
    number.textContent = String(index + 1);

    const body = document.createElement('span');
    body.className = 'collision-report-item-body';
    const meta = document.createElement('span');
    meta.className = 'collision-report-item-meta';
    const type = document.createElement('span');
    type.className = 'collision-report-item-type';
    type.textContent = typeText;
    meta.append(type);
    if (locationText) {
      const location = document.createElement('span');
      location.className = 'collision-report-item-location';
      location.textContent = locationText;
      meta.append(location);
    }
    body.append(meta);
    if (detailText) {
      const detail = document.createElement('span');
      detail.className = 'collision-report-item-detail';
      detail.textContent = detailText;
      body.append(detail);
    }
    button.append(number, body);
    button.addEventListener('click', () => {
      void selectCollisionReportEvent(event);
    });
    item.append(button);
    return item;
  }

  function createCollisionLayerGroup(layerNumber, events) {
    const details = document.createElement('details');
    details.className = 'collision-layer';
    details.dataset.layer = String(layerNumber);
    details.open = openCollisionLayers.has(layerNumber);

    const counts = { workpiece: 0, self: 0, both: 0 };
    for (const event of events) counts[collisionKind(event)] += 1;

    const summary = document.createElement('summary');
    summary.className = 'collision-layer-summary';
    const chevron = document.createElement('span');
    chevron.className = 'collision-layer-chevron';
    chevron.setAttribute('aria-hidden', 'true');
    const title = document.createElement('span');
    title.className = 'collision-layer-title';
    title.textContent = `第 ${layerNumber} 层`;
    const stats = document.createElement('span');
    stats.className = 'collision-layer-stats';
    const statLabels = [];
    for (const [kind, label] of [
      ['workpiece', '工件'],
      ['self', '自碰撞'],
      ['both', '混合'],
    ]) {
      if (!counts[kind]) continue;
      const badge = document.createElement('span');
      badge.className = 'collision-layer-stat';
      badge.dataset.kind = kind;
      badge.textContent = `${label} ${counts[kind]}`;
      statLabels.push(`${label} ${counts[kind]} 处`);
      stats.append(badge);
    }
    const excessValues = events
      .map((event) => event.workpiece_collision?.excess_deg)
      .filter(Number.isFinite);
    if (excessValues.length) {
      const maximumExcess = Math.max(...excessValues);
      const excessBadge = document.createElement('span');
      excessBadge.className = 'collision-layer-excess';
      excessBadge.textContent = `超出 ${maximumExcess.toFixed(2)}°`;
      stats.append(excessBadge);
      statLabels.push(`最大超出 ${maximumExcess.toFixed(2)}°`);
    }
    const total = document.createElement('span');
    total.className = 'collision-layer-total';
    total.textContent = `共 ${events.length} 处`;
    stats.append(total);
    summary.append(chevron, title, stats);
    summary.setAttribute('aria-label',
      `第 ${layerNumber} 层，${statLabels.join('，')}，共 ${events.length} 处`);

    const list = document.createElement('ol');
    list.className = 'collision-layer-events';
    list.setAttribute('aria-label', `第 ${layerNumber} 层碰撞位置`);
    events.forEach((event, index) => {
      list.append(createCollisionEventItem(event, index));
    });
    details.append(summary, list);
    details.addEventListener('toggle', () => {
      if (details.open) openCollisionLayers.add(layerNumber);
      else openCollisionLayers.delete(layerNumber);
    });
    return details;
  }

  function motionEventLocation(event) {
    if (Number.isFinite(event.command_index) && event.command_index >= 0) {
      return `指令 ${event.command_index + 1}`;
    }
    return Number.isFinite(event.step) ? `步骤 ${event.step}` : '';
  }

  function motionEventDetailText(event) {
    const parts = [...new Set((event.details ?? [])
      .map((detail) => String(detail).trim().replace(/[。；;]+$/u, ''))
      .filter(Boolean))];
    return parts.length ? `${parts.join('；')}。` : '';
  }

  function createMotionEventItem(event, index) {
    const locationText = motionEventLocation(event);
    const typeText = event.label || '关节跳变';
    const detailText = motionEventDetailText(event);
    const description = detailText ? `${typeText}：${detailText}` : typeText;

    const item = document.createElement('li');
    const button = document.createElement('button');
    button.type = 'button';
    button.className = 'collision-report-item motion-report-item';
    button.dataset.kind = 'motion';
    button.dataset.eventKey = collisionEventKey(event);
    button.title = description;
    button.setAttribute(
      'aria-label',
      `第 ${index + 1} 处关节诊断，${description}`
        + `${locationText ? `，${locationText}` : ''}，点击定位`,
    );

    const number = document.createElement('span');
    number.className = 'collision-report-number';
    number.setAttribute('aria-hidden', 'true');
    number.textContent = String(index + 1);

    const body = document.createElement('span');
    body.className = 'collision-report-item-body';
    const meta = document.createElement('span');
    meta.className = 'collision-report-item-meta';
    const type = document.createElement('span');
    type.className = 'collision-report-item-type';
    type.textContent = typeText;
    meta.append(type);
    if (locationText) {
      const location = document.createElement('span');
      location.className = 'collision-report-item-location';
      location.textContent = locationText;
      meta.append(location);
    }
    body.append(meta);
    if (detailText) {
      const detail = document.createElement('span');
      detail.className = 'collision-report-item-detail';
      detail.textContent = detailText;
      body.append(detail);
    }
    button.append(number, body);
    button.addEventListener('click', () => {
      void selectCollisionReportEvent(event);
    });
    item.append(button);
    return item;
  }

  function createMotionLayerGroup(layerNumber, events) {
    const details = document.createElement('details');
    details.className = 'collision-layer motion-layer';
    details.dataset.layer = String(layerNumber);
    details.open = openCollisionLayers.has(layerNumber);

    const counts = {
      joint_jump: 0,
      a4_a6_reversal: 0,
    };
    for (const event of events) {
      for (const kind of event.kinds ?? []) {
        if (kind in counts) counts[kind] += 1;
      }
    }

    const summary = document.createElement('summary');
    summary.className = 'collision-layer-summary';
    const chevron = document.createElement('span');
    chevron.className = 'collision-layer-chevron';
    chevron.setAttribute('aria-hidden', 'true');
    const title = document.createElement('span');
    title.className = 'collision-layer-title';
    title.textContent = `第 ${layerNumber} 层`;
    const stats = document.createElement('span');
    stats.className = 'collision-layer-stats';
    const statLabels = [];
    for (const [kind, label] of [
      ['joint_jump', '单关节变化'],
      ['a4_a6_reversal', 'A4/A6反向'],
    ]) {
      if (!counts[kind]) continue;
      const badge = document.createElement('span');
      badge.className = 'collision-layer-stat';
      badge.dataset.kind = 'motion';
      badge.textContent = `${label} ${counts[kind]}`;
      statLabels.push(`${label} ${counts[kind]} 处`);
      stats.append(badge);
    }
    const total = document.createElement('span');
    total.className = 'collision-layer-total';
    total.textContent = `共 ${events.length} 处`;
    stats.append(total);
    summary.append(chevron, title, stats);
    summary.setAttribute(
      'aria-label',
      `第 ${layerNumber} 层，${statLabels.join('，')}，共 ${events.length} 处`,
    );

    const list = document.createElement('ol');
    list.className = 'collision-layer-events';
    list.setAttribute('aria-label', `第 ${layerNumber} 层关节诊断位置`);
    events.forEach((event, index) => {
      list.append(createMotionEventItem(event, index));
    });
    details.append(summary, list);
    details.addEventListener('toggle', () => {
      if (details.open) openCollisionLayers.add(layerNumber);
      else openCollisionLayers.delete(layerNumber);
    });
    return details;
  }

  function collisionJobProgress(job, event) {
    const entry = job?.timeline?.layers.find((layer) => layer.layer === event.layer);
    return entry ? job.timeline.progressAt(entry, event.step) : 0;
  }

  async function showCollisionPathPoint(layerNumber, step) {
    if (!pathResult) return;
    if (displayMode !== 'paths') showDisplay('paths');
    if (robotPlayback || robotPoseRequest) cancelRobotMotion();
    const targetIndex = Math.min(
      Math.max(0, sliceItems.length - 1),
      Math.max(0, layerNumber - 1),
    );
    if (loadedPathLayer === targetIndex && loadedPathPayload) {
      const last = Math.max(0, pathPreview.stepCount - 1);
      const targetStep = Number.isFinite(step) ? step : 0;
      pathProgress.value = Math.min(last, Math.max(0, targetStep));
      pathCommand.hidden = false;
      setPathProgressMode(true);
      updatePathProgress();
      render();
      return;
    }

    cancelPathLayerRequest();
    if (loadedPathLayer !== undefined) pathPreview.setLayer();
    loadedPathLayer = undefined;
    loadedPathPayload = undefined;
    const result = pathResult;
    const maximum = Number(layerMax.max);
    const upper = Number.isFinite(maximum) ? Math.min(targetIndex, maximum) : targetIndex;
    layerMax.value = String(upper);
    if (layerMin.valueAsNumber > upper) layerMin.value = String(upper);
    const request = { controller: new AbortController(), upper };
    pathLayerRequest = request;
    pathCommand.hidden = true;
    setPathProgressMode(true);
    await loadPathLayer(result, request, step);
    if (pathResult !== result) return;
    applyLayerRange();
    render();
  }

  async function focusCollisionEvent(event) {
    const layer = collisionLayer(event);
    if (layer === null) return;
    if (fullRobotMode()) {
      if (!robotJob || robotJob.result !== pathResult) {
        await prepareRobotJob();
      }
      if (!robotJob || robotJob.result !== pathResult) {
        const deadline = performance.now() + 5000;
        while (robotJobRequest && robotJobRequest.result === pathResult
            && performance.now() < deadline) {
          await new Promise((resolve) => window.setTimeout(resolve, 40));
        }
      }
      if (!fullRobotMode() || !robotJob || robotJob.result !== pathResult) return;
      const progress = collisionJobProgress(robotJob, event);
      pathCommand.hidden = false;
      robotJobProgress.value = progress;
      await seekRobotJob(progress);
      return;
    }
    await showCollisionPathPoint(layer, event.step);
  }

  async function selectCollisionReportEvent(event) {
    activeCollisionEvent = event;
    markActiveCollisionReportItem(event, true);
    await focusCollisionEvent(event);
  }

  function selectCollisionReportTab(tab) {
    if (tab === 'motion' && !robotMode()) return;
    if (collisionReportTab === tab) return;
    collisionReportTab = tab;
    activeCollisionEvent = null;
    renderCollisionReport();
  }

  function updateMotionOptimizeControls(motionEvents) {
    const active = (
      robotMode()
      && collisionScanState === 'ready'
      && collisionScanResult === pathResult
    );
    const visible = active && motionEvents.length > 0;
    motionOptimizePanel.hidden = !visible;
    if (!visible) return;
    const running = motionOptimizeState === 'running'
      || motionOptimizeState === 'cancelling';
    motionOptimizeCount.textContent = `${motionEvents.length} 处`;
    motionOptimizeButton.disabled = running;
    motionOptimizeButton.textContent = motionOptimizeState === 'running'
      ? '正在优化…'
      : motionOptimizeState === 'done'
        ? '重新优化'
        : '优化关节跳变';
    motionOptimizeCancel.hidden = !(running || motionOptimizeState === 'done');
    motionOptimizeCancel.disabled = motionOptimizeState === 'cancelling';
    motionOptimizeCancel.textContent = motionOptimizeState === 'cancelling'
      ? '正在取消…'
      : '取消优化';
    motionOptimizeStatus.textContent = motionOptimizeMessage
      || '对关节跳变位置进行局部重逆解和运动平滑。';
    if (motionOptimizeState === 'error') motionOptimizeStatus.dataset.state = 'error';
    else if (motionOptimizeState === 'done') motionOptimizeStatus.dataset.state = 'complete';
    else delete motionOptimizeStatus.dataset.state;
  }

  function renderCollisionReport() {
    const snapshot = collisionReportSnapshot();
    const robot = robotMode();
    motionReportTab.hidden = !robot;
    if (!robot) collisionReportTab = 'collision';

    if (!snapshot) {
      collisionReport.hidden = true;
      collisionReportCount.textContent = '—';
      collisionReportStatus.hidden = true;
      collisionReportStatus.textContent = '';
      collisionReportProgress.hidden = true;
      motionReportNotice.hidden = true;
      delete motionReportTab.dataset.state;
      collisionReportList.hidden = true;
      collisionReportList.replaceChildren();
      motionOptimizePanel.hidden = true;
      delete collisionReport.dataset.state;
      return;
    }

    const showMotion = robot && collisionReportTab === 'motion';
    collisionReport.hidden = false;
    collisionReport.dataset.state = snapshot.state;
    collisionReportTitle.setAttribute('aria-selected', String(!showMotion));
    motionReportTab.setAttribute('aria-selected', String(showMotion));
    collisionReport.setAttribute(
      'aria-labelledby',
      showMotion ? 'motion-report-tab' : 'collision-report-title',
    );
    collisionReportStatus.hidden = true;
    collisionReportStatus.textContent = '';
    collisionReportProgress.hidden = true;
    collisionReportProgress.value = 0;
    motionReportNotice.hidden = true;
    collisionReportList.hidden = true;
    collisionReportList.replaceChildren();

    if (snapshot.state === 'checking') {
      const percent = Math.max(
        0,
        Math.min(100, Number.isFinite(collisionScanProgress.percent)
          ? collisionScanProgress.percent : 0),
      );
      collisionReportCount.textContent = `${Math.round(percent)}%`;
      collisionReportStatus.textContent = collisionScanProgress.stage
        || (showMotion ? '正在检查关节跳变…' : '正在检查全部层碰撞…');
      collisionReportStatus.hidden = false;
      collisionReportProgress.hidden = false;
      collisionReportProgress.value = percent;
      motionOptimizePanel.hidden = true;
      delete motionReportTab.dataset.state;
      markActiveCollisionReportItem(activeCollisionEvent);
      return;
    }
    if (snapshot.state === 'error') {
      collisionReportCount.textContent = '失败';
      collisionReportStatus.textContent = snapshot.message;
      collisionReportStatus.hidden = false;
      motionOptimizePanel.hidden = true;
      delete motionReportTab.dataset.state;
      markActiveCollisionReportItem(activeCollisionEvent);
      return;
    }

    const motionEvents = [...(snapshot.motionEvents ?? [])].sort((first, second) => (
      (collisionLayer(first) ?? Number.MAX_SAFE_INTEGER)
      - (collisionLayer(second) ?? Number.MAX_SAFE_INTEGER)
      || (first.step ?? 0) - (second.step ?? 0)
    ));
    if (motionEvents.length) motionReportTab.dataset.state = 'warning';
    else delete motionReportTab.dataset.state;

    if (showMotion) {
      if (!motionEvents.length) {
        collisionReport.dataset.state = 'clear';
        collisionReportCount.textContent = '0 处';
        collisionReportStatus.textContent = '未发现关节跳变';
        collisionReportStatus.hidden = false;
        updateMotionOptimizeControls(motionEvents);
        markActiveCollisionReportItem(activeCollisionEvent);
        return;
      }

      const grouped = new Map();
      for (const event of motionEvents) {
        const layer = collisionLayer(event) ?? 0;
        if (!grouped.has(layer)) grouped.set(layer, []);
        grouped.get(layer).push(event);
      }
      collisionReport.dataset.state = 'warning';
      collisionReportCount.textContent = `${grouped.size} 层 · ${motionEvents.length} 处`;
      const thresholds = snapshot.motion?.thresholds_deg;
      if (thresholds) {
        collisionReportStatus.textContent = (
          `判定条件为单节点变化 > ${thresholds.joint_jump}°，`
          + `A4/A6 反向均 > ${thresholds.a4_a6_reversal}°。`
        );
        collisionReportStatus.hidden = false;
      }
      motionReportNotice.hidden = false;
      collisionReportList.hidden = false;
      collisionReportList.setAttribute(
        'aria-label',
        `关节诊断层列表，共 ${grouped.size} 层 ${motionEvents.length} 处`,
      );
      for (const [layer, layerEvents] of grouped) {
        collisionReportList.append(createMotionLayerGroup(layer, layerEvents));
      }
      updateMotionOptimizeControls(motionEvents);
      markActiveCollisionReportItem(activeCollisionEvent);
      return;
    }

    updateMotionOptimizeControls(motionEvents);
    const events = [...(snapshot.events ?? [])].sort((first, second) => (
      (collisionLayer(first) ?? Number.MAX_SAFE_INTEGER)
      - (collisionLayer(second) ?? Number.MAX_SAFE_INTEGER)
      || (first.step ?? 0) - (second.step ?? 0)
    ));
    if (!events.length) {
      collisionReport.dataset.state = 'clear';
      collisionReportCount.textContent = '0 处';
      collisionReportStatus.textContent = '无碰撞';
      collisionReportStatus.hidden = false;
      markActiveCollisionReportItem(activeCollisionEvent);
      return;
    }

    const grouped = new Map();
    for (const event of events) {
      const layer = collisionLayer(event) ?? 0;
      if (!grouped.has(layer)) grouped.set(layer, []);
      grouped.get(layer).push(event);
    }
    collisionReport.dataset.state = 'collision';
    collisionReportCount.textContent = `${grouped.size} 层 · ${events.length} 处`;
    collisionReportList.hidden = false;
    collisionReportList.setAttribute('aria-label',
      `碰撞层列表，共 ${grouped.size} 层 ${events.length} 处`);
    for (const [layer, layerEvents] of grouped) {
      collisionReportList.append(createCollisionLayerGroup(layer, layerEvents));
    }
    markActiveCollisionReportItem(activeCollisionEvent);
  }

  function scheduleCollisionReportAutoHide() {
    clearCollisionReportAutoHide();
    collisionReportHideTimer = window.setTimeout(() => {
      collisionReportHideTimer = undefined;
      if (collisionScanState !== 'ready'
          || collisionScanEvents.length
          || collisionScanMotionEvents.length
          || collisionScanResult !== pathResult) return;
      collisionReportAutoHidden = true;
      renderCollisionReport();
    }, 5000);
  }

  function collisionCacheAvailable(result = pathResult) {
    return Boolean(result && collisionScanState === 'ready' && collisionScanResult === result);
  }

  function cachedJointLayer(layerNumber) {
    if (!collisionCacheAvailable()) return null;
    const layer = collisionScanLayers.get(Number(layerNumber));
    return Array.isArray(layer?.joints_deg) ? layer : null;
  }

  function cachedJointsDeg(layerNumber, step) {
    const sequence = cachedJointLayer(layerNumber)?.joints_deg;
    if (!sequence) return null;
    const joints = sequence[Math.round(step)];
    return Array.isArray(joints) && joints.length === 6 && joints.every(Number.isFinite)
      ? joints : null;
  }

  function motionEventAt(layerNumber, step) {
    if (!Number.isFinite(layerNumber) || !Number.isFinite(step)) return null;
    return collisionScanMotionEventMap.get(
      `${Number(layerNumber)}:${Math.round(step)}`,
    ) ?? null;
  }

  function cachedRobotSolution(layerNumber, step) {
    if (!robot?.poseFromJoints) return null;
    const joints = cachedJointsDeg(layerNumber, step);
    if (!joints) return null;
    const eventKey = `${layerNumber}:${Math.round(step)}`;
    const violations = collisionScanEventMap.get(eventKey)
      ?.self_collisions ?? [];
    const motionWarning = motionEventAt(layerNumber, step);
    return {
      reachable: violations.length === 0,
      pose: robot.poseFromJoints(joints),
      joint_limit_violations: violations,
      ...(violations.length ? { error: '该路径点会使关节超出限位。' } : {}),
      ...(motionWarning ? { motion_warning: motionWarning } : {}),
    };
  }

  function syncLayerCollisionPreview(layerNumber) {
    if (!robotMode() || !collisionCacheAvailable()) return;
    pathPreview.setRobotCollisions(
      collisionScanEvents.filter((event) => event.layer === layerNumber));
    pathPreview.setProgress(pathProgress.valueAsNumber, true);
  }

  async function waitForCollisionScan(result = pathResult) {
    if (!result || result !== pathResult) return false;
    if (collisionCacheAvailable(result)) return true;
    if ((!collisionScanRequest || collisionScanRequest.result !== result)
        && collisionScanState !== 'error') {
      void requestCollisionScan(result);
    }
    const deadline = performance.now() + 60000;
    while (pathResult === result && performance.now() < deadline) {
      if (collisionCacheAvailable(result)) return true;
      if (!collisionScanRequest && collisionScanState === 'error') return false;
      if (!collisionScanRequest && collisionScanState !== 'checking') return false;
      await new Promise((resolve) => window.setTimeout(resolve, 25));
    }
    return false;
  }

  async function requestCollisionScan(result = pathResult) {
    cancelCollisionScan();
    if (motionOptimizeRequest || motionOptimizeJobId) cancelMotionOptimize();
    clearCollisionReportAutoHide();
    if (!result || result !== pathResult || pathsDirty || pathRequest) {
      resetCollisionScanState();
      renderCollisionReport();
      return;
    }
    const useRobot = robotMode();
    const weight = useRobot ? krlSettings.tcp_z_world_weight : 1.0;
    const keepMotionTab = useRobot && collisionReportTab === 'motion';
    const jobId = createProgressJobId();
    const request = {
      controller: new AbortController(),
      result,
      robot: useRobot,
      weight,
      jobId,
    };
    collisionScanRequest = request;
    collisionScanResult = undefined;
    collisionScanState = 'checking';
    collisionScanError = '';
    collisionScanProgress = { percent: 0, stage: '准备检查', state: 'running' };
    collisionScanEvents = [];
    collisionScanLayers = new Map();
    collisionScanEventMap = new Map();
    collisionScanMotion = null;
    collisionScanMotionEvents = [];
    collisionScanMotionEventMap = new Map();
    collisionReportTab = 'collision';
    collisionReportAutoHidden = false;
    openCollisionLayers = new Set();
    renderCollisionReport();

    const query = addPathDisplaySettings(new URLSearchParams({
      path_run_id: result.path_run_id,
      tcp_z_world_weight: weight,
      workpiece_only: useRobot ? '0' : '1',
      job_id: jobId,
    }), result.settings);
    if (Number.isFinite(krlSettings.joint_jump_threshold_deg)) {
      query.set('joint_jump_threshold_deg', krlSettings.joint_jump_threshold_deg);
    }
    if (Number.isFinite(krlSettings.a4_a6_reversal_threshold_deg)) {
      query.set('a4_a6_reversal_threshold_deg', krlSettings.a4_a6_reversal_threshold_deg);
    }
    startCollisionProgressPoll(jobId);
    try {
      const response = await fetch(`/api/toolpaths/robot-collisions?${query}`, {
        signal: request.controller.signal,
        cache: 'no-store',
      });
      const payload = await response.json();
      if (!response.ok) throw new Error(payload.error || `HTTP ${response.status}`);
      if (collisionScanRequest !== request || pathResult !== result
          || pathsDirty || robotMode() !== useRobot) return;
      stopCollisionProgressPoll();
      collisionScanProgress = { percent: 100, stage: '检查完成', state: 'complete' };
      collisionScanResult = result;
      collisionScanState = 'ready';
      collisionScanError = '';
      collisionScanEvents = Array.isArray(payload.events) ? payload.events : [];
      collisionScanLayers = new Map(
        (Array.isArray(payload.layers) ? payload.layers : [])
          .map((layer) => [Number(layer.layer), layer]),
      );
      collisionScanEventMap = new Map(
        collisionScanEvents.map((event) => [`${event.layer}:${event.step}`, event]),
      );
      collisionScanMotion = payload.motion_diagnostics ?? null;
      collisionScanMotionEvents = Array.isArray(collisionScanMotion?.events)
        ? collisionScanMotion.events
        : [];
      collisionScanMotionEventMap = new Map(
        collisionScanMotionEvents.map((event) => [
          `${event.layer}:${event.step}`,
          event,
        ]),
      );
      collisionReportTab = keepMotionTab
        ? 'motion'
        : (collisionScanEvents.length
          ? 'collision'
          : (collisionScanMotionEvents.length ? 'motion' : 'collision'));
      robotJobProgressValue.title = '';
      renderCollisionReport();
      if (!collisionScanEvents.length && !collisionScanMotionEvents.length) {
        scheduleCollisionReportAutoHide();
      }
      if (robotJob && robotJob.result === result) {
        rebuildJobCollisionEvents(robotJob);
      }
      if (loadedPathLayer !== undefined && displayMode === 'paths') {
        syncLayerCollisionPreview(loadedPathLayer + 1);
        if (!robotPlayback && robotMode()) {
          if (fullRobotMode() && robotJob?.result === result && !robotJobRequest) {
            void seekRobotJob(robotJobProgress.valueAsNumber);
          } else if (!fullRobotMode()) {
            const command = pathPreview.commandAtStep(pathProgress.valueAsNumber);
            if (command) void positionRobot(command);
          }
        }
      }
    } catch (error) {
      if (error.name !== 'AbortError' && collisionScanRequest === request) {
        stopCollisionProgressPoll();
        collisionScanState = 'error';
        collisionScanError = error.message;
        robotJobProgressValue.title = `机械臂仿真检查失败：${error.message}`;
        renderCollisionReport();
      }
    } finally {
      if (collisionScanRequest === request) stopCollisionProgressPoll();
      if (collisionScanRequest === request) collisionScanRequest = undefined;
    }
  }

  async function startMotionOptimize() {
    if (
      motionOptimizeState === 'running'
      || motionOptimizeState === 'cancelling'
      || !pathResult
      || pathsDirty
      || !robotMode()
      || !collisionScanMotionEvents.length
    ) return;
    motionOptimizeRequest?.abort();
    const controller = new AbortController();
    motionOptimizeRequest = controller;
    motionOptimizeState = 'running';
    motionOptimizeMessage = '准备优化关节跳变';
    updateMotionOptimizeControls(collisionScanMotionEvents);

    const result = pathResult;
    const jobId = createProgressJobId();
    motionOptimizeJobId = jobId;
    const query = addPathDisplaySettings(new URLSearchParams({
      path_run_id: result.path_run_id,
      tcp_z_world_weight: krlSettings.tcp_z_world_weight,
      job_id: jobId,
    }), result.settings);
    if (Number.isFinite(krlSettings.joint_jump_threshold_deg)) {
      query.set('joint_jump_threshold_deg', krlSettings.joint_jump_threshold_deg);
    }
    if (Number.isFinite(krlSettings.a4_a6_reversal_threshold_deg)) {
      query.set(
        'a4_a6_reversal_threshold_deg',
        krlSettings.a4_a6_reversal_threshold_deg,
      );
    }
    startCollisionProgressPoll(jobId, (progress) => {
      if (motionOptimizeRequest !== controller || !progress) return;
      motionOptimizeMessage = `${Math.round(progress.percent)}% · ${progress.stage}`;
      updateMotionOptimizeControls(collisionScanMotionEvents);
    });

    try {
      const response = await fetch(`/api/toolpaths/robot-motion-optimize?${query}`, {
        signal: controller.signal,
        cache: 'no-store',
      });
      const payload = await response.json();
      if (!response.ok) throw new Error(payload.error || `HTTP ${response.status}`);
      if (
        motionOptimizeRequest !== controller
        || pathResult !== result
        || pathsDirty
      ) return;
      stopCollisionProgressPoll();
      for (const layer of payload.optimized_layers ?? []) {
        const cached = collisionScanLayers.get(Number(layer.layer));
        if (cached) cached.joints_deg = layer.joints_deg;
      }
      collisionScanMotion = payload.motion_diagnostics ?? null;
      collisionScanMotionEvents = Array.isArray(collisionScanMotion?.events)
        ? collisionScanMotion.events
        : [];
      collisionScanMotionEventMap = new Map(
        collisionScanMotionEvents.map((event) => [
          `${event.layer}:${event.step}`,
          event,
        ]),
      );
      const optimization = payload.optimization ?? {};
      motionOptimizeJobId = undefined;
      motionOptimizeState = 'done';
      motionOptimizeMessage = (
        `已优化 ${optimization.accepted_interval_count ?? 0}/`
        + `${optimization.interval_count ?? 0} 段，关节跳变 `
        + `${optimization.before_event_count ?? 0} → `
        + `${optimization.after_event_count ?? 0} 处`
      );
      collisionReportTab = 'motion';
      if (robotJob && robotJob.result === result) {
        robotJob.selfEvents = new Map();
        rebuildJobCollisionEvents(robotJob);
      }
      renderCollisionReport();
      if (loadedPathLayer !== undefined && displayMode === 'paths') {
        if (fullRobotMode() && robotJob?.result === result) {
          await seekRobotJob(robotJobProgress.valueAsNumber);
        } else if (!fullRobotMode()) {
          const command = pathPreview.commandAtStep(pathProgress.valueAsNumber);
          if (command) await positionRobot(command);
        }
      }
    } catch (error) {
      if (error.name !== 'AbortError' && motionOptimizeRequest === controller) {
        motionOptimizeJobId = undefined;
        stopCollisionProgressPoll();
        motionOptimizeState = 'error';
        motionOptimizeMessage = `优化失败：${error.message}`;
        renderCollisionReport();
      }
    } finally {
      if (motionOptimizeRequest === controller) {
        stopCollisionProgressPoll();
        motionOptimizeRequest = undefined;
      }
    }
  }

  async function cancelMotionOptimization() {
    if (motionOptimizeState === 'running') {
      const controller = motionOptimizeRequest;
      const jobId = motionOptimizeJobId;
      motionOptimizeState = 'cancelling';
      motionOptimizeMessage = '正在取消优化…';
      updateMotionOptimizeControls(collisionScanMotionEvents);
      if (jobId) {
        await fetch('/api/toolpath-cancel', {
          method: 'POST',
          headers: { 'Content-Type': 'application/json' },
          body: JSON.stringify({ job_id: jobId }),
        }).catch(() => {});
      }
      controller?.abort();
      if (motionOptimizeRequest === controller) motionOptimizeRequest = undefined;
      motionOptimizeJobId = undefined;
      stopCollisionProgressPoll();
      motionOptimizeState = 'cancelled';
      motionOptimizeMessage = '已取消优化，已恢复原关节序列。';
      renderCollisionReport();
      return;
    }
    if (motionOptimizeState !== 'done' || !pathResult || pathsDirty) return;
    motionOptimizeState = 'cancelling';
    motionOptimizeMessage = '正在恢复原关节序列…';
    updateMotionOptimizeControls(collisionScanMotionEvents);
    const result = pathResult;
    const query = addPathDisplaySettings(new URLSearchParams({
      path_run_id: result.path_run_id,
      tcp_z_world_weight: krlSettings.tcp_z_world_weight,
      restore: '1',
    }), result.settings);
    if (Number.isFinite(krlSettings.joint_jump_threshold_deg)) {
      query.set('joint_jump_threshold_deg', krlSettings.joint_jump_threshold_deg);
    }
    if (Number.isFinite(krlSettings.a4_a6_reversal_threshold_deg)) {
      query.set(
        'a4_a6_reversal_threshold_deg',
        krlSettings.a4_a6_reversal_threshold_deg,
      );
    }
    try {
      const response = await fetch(`/api/toolpaths/robot-motion-optimize?${query}`, {
        cache: 'no-store',
      });
      const payload = await response.json();
      if (!response.ok) throw new Error(payload.error || `HTTP ${response.status}`);
      if (pathResult !== result || pathsDirty) return;
      for (const layer of payload.optimized_layers ?? []) {
        const cached = collisionScanLayers.get(Number(layer.layer));
        if (cached) cached.joints_deg = layer.joints_deg;
      }
      collisionScanMotion = payload.motion_diagnostics ?? null;
      collisionScanMotionEvents = Array.isArray(collisionScanMotion?.events)
        ? collisionScanMotion.events
        : [];
      collisionScanMotionEventMap = new Map(
        collisionScanMotionEvents.map((event) => [
          `${event.layer}:${event.step}`,
          event,
        ]),
      );
      motionOptimizeState = 'cancelled';
      motionOptimizeMessage = '已取消优化，已恢复原关节序列。';
      if (robotJob && robotJob.result === result) {
        robotJob.selfEvents = new Map();
        rebuildJobCollisionEvents(robotJob);
      }
      renderCollisionReport();
      if (loadedPathLayer !== undefined && displayMode === 'paths') {
        if (fullRobotMode() && robotJob?.result === result) {
          await seekRobotJob(robotJobProgress.valueAsNumber);
        } else if (!fullRobotMode()) {
          const command = pathPreview.commandAtStep(pathProgress.valueAsNumber);
          if (command) await positionRobot(command);
        }
      }
    } catch (error) {
      motionOptimizeState = 'error';
      motionOptimizeMessage = `取消优化失败：${error.message}`;
      renderCollisionReport();
    }
  }

  function mergeCollisionEvent(existing, incoming) {
    if (!existing) return { ...incoming };
    const types = [...new Set([...(existing.types ?? []), ...(incoming.types ?? [])])];
    const details = [...new Set([...(existing.details ?? []), ...(incoming.details ?? [])])];
    const selfCollisions = [];
    const seen = new Set();
    for (const item of [...(existing.self_collisions ?? []), ...(incoming.self_collisions ?? [])]) {
      const key = `${item.joint}:${item.angle_deg}`;
      if (seen.has(key)) continue;
      seen.add(key);
      selfCollisions.push(item);
    }
    return {
      ...existing,
      ...incoming,
      types,
      label: collisionLabelForTypes(types),
      details,
      self_collisions: selfCollisions,
    };
  }

  function makeSelfCollisionEvent(solution, layerNumber, step, command) {
    const violations = solution?.joint_limit_violations ?? [];
    if (!violations.length) return null;
    const commandIndex = command?.index >= 0 ? command.index : 0;
    return {
      layer: layerNumber,
      step,
      command_index: commandIndex,
      path_role: command?.role,
      position_mm: command && Number.isFinite(command.x)
        ? [command.x, command.y, command.z] : undefined,
      types: ['self'],
      label: '机器人自碰撞',
      details: selfViolationDetails(violations),
      self_collisions: violations,
    };
  }

  function recordPathSelfCollision(solution, step, command) {
    if (!robotMode() || fullRobotMode() || loadedPathLayer === undefined) return;
    const layerNumber = loadedPathLayer + 1;
    const incoming = makeSelfCollisionEvent(solution, layerNumber, step, command);
    if (!incoming) return;
    const index = pathCollisionEvents.findIndex((event) => event.step === step);
    if (index >= 0) {
      pathCollisionEvents[index] = mergeCollisionEvent(pathCollisionEvents[index], incoming);
    } else {
      pathCollisionEvents.push(incoming);
    }
    pathCollisionEvents.sort((first, second) => first.step - second.step);
    pathCollisionEvents.forEach((event, order) => { event.order = order + 1; });
    pathPreview.setRobotCollisions(pathCollisionEvents);
    pathPreview.setProgress(pathProgress.valueAsNumber, true);
  }

  function rebuildJobCollisionEvents(job) {
    const combined = new Map();
    const scannedEvents = collisionScanState === 'ready' && collisionScanResult === job.result
      ? collisionScanEvents : [];
    for (const event of [...scannedEvents, ...(job.selfEvents?.values() ?? [])]) {
      const key = `${event.layer}:${event.step}`;
      combined.set(key, mergeCollisionEvent(combined.get(key), event));
    }
    const events = [...combined.values()];
    events.sort((first, second) => (
      first.layer - second.layer || first.step - second.step
    ));
    events.forEach((event, index) => {
      const entry = job.timeline.layers.find((layer) => layer.layer === event.layer);
      event.order = index + 1;
      event.job_progress = entry ? job.timeline.progressAt(entry, event.step) : 0;
    });
    job.collisionEvents = events;
    robotJobCollisionEvents = events;
    if (loadedPathLayer !== undefined && loadedPathLayer + 1 === job.location?.layer?.layer) {
      pathPreview.setRobotCollisions(
        events.filter((event) => event.layer === loadedPathLayer + 1));
      pathPreview.setProgress(pathProgress.valueAsNumber, true);
      updatePathProgress(false);
    }
    return events;
  }

  function recordJobSelfCollision(solution, layerNumber, step, command) {
    if (!robotJob || !fullRobotMode()) return;
    const incoming = makeSelfCollisionEvent(solution, layerNumber, step, command);
    if (!incoming) return;
    robotJob.selfEvents ??= new Map();
    const key = `${layerNumber}:${step}`;
    robotJob.selfEvents.set(key, mergeCollisionEvent(robotJob.selfEvents.get(key), incoming));
    rebuildJobCollisionEvents(robotJob);
  }

  function clearPathCollisionEvents() {
    pathCollisionEvents = [];
  }

  function clearRobotJobCollisionEvents() {
    robotJobCollisionEvents = [];
  }

  function fullRobotMode() {
    return robotMode() && robotPlayMode.value === 'job';
  }

  function robotPlatformOrigin() {
    if (platformWorldOrigin) return platformWorldOrigin.slice();
    return [center.x, center.y, bounds.isEmpty() ? 0 : bounds.min.z];
  }

  function setRobotStatus(text, state = 'ready', title = '') {
    if (robotStatus.textContent !== text) robotStatus.textContent = text;
    robotStatus.dataset.state = state;
    if (title) robotStatus.title = title;
    else robotStatus.removeAttribute('title');
  }

  function updateRobotControls() {
    const wholeJob = fullRobotMode();
    const ready = Boolean(robot && robotMode() && !pathsDirty && !pathRequest && displayMode === 'paths');
    const speedValid = Number.isFinite(robotPlaySpeed.valueAsNumber)
      && robotPlaySpeed.valueAsNumber > 0;
    const timeline = robotJob && robotJob.result === pathResult ? robotJob.timeline : undefined;
    robotControls.hidden = !robotMode();
    robotPlay.textContent = robotPlayback ? '停止' : (wholeJob ? '播放全过程' : '播放本层');
    robotPlay.disabled = !robotPlayback && (!ready
      || !speedValid
      || (wholeJob ? !timeline?.totalSteps : !loadedPathPayload || pathPreview.stepCount < 2));
    pathLayerProgress.hidden = wholeJob;
    robotJobTimeline.hidden = !wholeJob;
    robotJobProgress.disabled = !wholeJob || !ready || !timeline?.totalSteps;
    for (const button of robotStageButtons) {
      const unavailable = button.dataset.robotStage === 'calibration' && !timeline?.calibrationSteps;
      button.hidden = unavailable;
      button.disabled = robotJobProgress.disabled || unavailable;
    }
    layerControl.hidden = sliceItems.length === 0 || (wholeJob && displayMode === 'paths');
  }

  function stopRobotPlayback() {
    robotPlayback?.abort();
    robotPlayback = undefined;
    updateRobotControls();
  }

  function cancelRobotMotion() {
    stopRobotPlayback();
    robotPoseRequest?.abort();
    robotPoseRequest = undefined;
  }

  function showRobotPose(solution, activity) {
    const violations = solution?.joint_limit_violations ?? [];
    if (solution?.pose) {
      robot.setPose(solution.pose, violations);
      if (Array.isArray(solution.pose.joints_deg)) {
        if (solution.reachable) robotSeed = solution.pose.joints_deg;
        robotJoints.hidden = false;
        robotJoints.textContent = robotSeed
          .map((value, index) => `A${index + 1} ${value.toFixed(1)}°`).join('  ');
      }
    } else {
      robot.setJointLimitViolations(violations);
      robotJoints.hidden = true;
    }
    if (!solution?.reachable) {
      const detail = selfViolationDetails(violations).join(' ')
        || solution?.error || '当前位置没有可用的机械臂逆解。';
      setRobotStatus(activity ? `${activity} · ${detail}` : detail, 'error');
      scheduleRender();
      // Keep playback running while the collision state stays visible.
      // Only a missing pose prevents the animation from continuing.
      return Boolean(solution?.pose);
    }
    if (!solution?.pose) {
      setRobotStatus('当前位置没有可用的机械臂位姿。', 'error');
      return false;
    }
    if (solution.motion_warning) {
      const detail = motionEventDetailText(solution.motion_warning);
      setRobotStatus(
        activity
          ? `${activity} · 关节跳变 · 必须用 KUKA 控制器或实机验证`
          : '关节跳变 · 必须用 KUKA 控制器或实机验证',
        'warning',
        detail,
      );
    } else {
      setRobotStatus(activity || (robotPlayback ? '正在播放本层路径' : '喷嘴已对准当前路径点'));
    }
    scheduleRender();
    return true;
  }

  async function positionRobot(command) {
    if (!robot || !robotMode() || fullRobotMode() || robotPlayback || pathsDirty || displayMode !== 'paths') return;
    robotPoseRequest?.abort();
    if (!command) {
      if (loadedPathPayload) setRobotStatus('本层没有可播放的路径');
      return;
    }
    const layerNumber = loadedPathLayer + 1;
    const cachedLayer = cachedJointLayer(layerNumber);
    if (cachedLayer) {
      const solution = cachedRobotSolution(layerNumber, pathProgress.valueAsNumber);
      showRobotPose(solution ?? { reachable: false, error: '该路径点没有可用的逆解。' });
      return;
    }
    if (collisionScanState === 'checking' && collisionScanResult !== pathResult) return;
    const controller = new AbortController();
    robotPoseRequest = controller;
    try {
      const result = await robot.solve([robotModule.commandTarget(command)], robotPlatformOrigin(), robotSeed,
        controller.signal, krlSettings.tcp_z_world_weight);
      if (!controller.signal.aborted) {
        recordPathSelfCollision(result.poses[0], pathProgress.valueAsNumber, command);
      }
      if (!controller.signal.aborted && robotPoseRequest === controller) showRobotPose(result.poses[0]);
    } catch (error) {
      if (!controller.signal.aborted) setRobotStatus(error.message, 'error');
    } finally {
      if (robotPoseRequest === controller) robotPoseRequest = undefined;
    }
  }

  function resetRobotJob() {
    robotJobRequest?.controller.abort();
    robotJobRequest = undefined;
    clearRobotJobCollisionEvents();
    activeCollisionEvent = null;
    markActiveCollisionReportItem(null);
    robotJob = undefined;
    robotJobProgress.value = 0;
    robotJobProgressValue.textContent = '起始姿态';
    updateRobotControls();
  }

  function robotJobLabel(location) {
    if (location.phase === 'entry') return location.progress === 0 ? '起始姿态' : '进场';
    if (location.phase === 'calibration') return '预挤出校准';
    if (location.phase === 'print') return `打印 · 第 ${location.layer.layer} 层`;
    return location.progress === 1 ? '已回到起始姿态' : '结束回位';
  }

  function showRobotJobProgress(job, value, layer, step) {
    const location = job.timeline.at(value);
    if (layer) Object.assign(location, { layer, step });
    job.location = location;
    const label = robotJobLabel(location);
    robotJobProgress.value = value;
    robotJobProgressValue.textContent = label;
    const percent = `${(value / Number(robotJobProgress.max) * 100).toFixed(1)}%`;
    robotJobProgress.setAttribute('aria-valuetext', `${label}，${percent}`);
    pathProgressControl.style.setProperty('--path-progress', percent);
    for (const button of robotStageButtons) {
      if (button.dataset.robotStage === location.phase) button.setAttribute('aria-current', 'step');
      else button.removeAttribute('aria-current');
    }
    return location;
  }

  async function prepareRobotJob() {
    if (!fullRobotMode() || !robot || !pathResult || pathsDirty || pathRequest || displayMode !== 'paths') return;
    if (!robotLayerRange) robotLayerRange = [layerMin.valueAsNumber, layerMax.valueAsNumber];
    if (robotJob?.result === pathResult || robotJobRequest?.result === pathResult) return;
    resetRobotJob();
    cancelPathLayerRequest();
    cancelPathBackgroundRequest();
    pathPreview.clearBackground();
    pathPreview.setLayer();
    loadedPathLayer = undefined;
    loadedPathPayload = undefined;
    robot.setPose(robot.homePose);
    robotSeed = robot.homePose.joints_deg;
    scheduleRender();
    const request = { result: pathResult, controller: new AbortController() };
    robotJobRequest = request;
    setRobotStatus('正在加载全过程进度');
    try {
      const query = addPathDisplaySettings(new URLSearchParams({ path_run_id: request.result.path_run_id }),
        request.result.settings);
      const [module, response] = await Promise.all([
        import('./robot_timeline.js'),
        fetch(`/api/toolpaths/robot-timeline?${query}`, { signal: request.controller.signal }),
      ]);
      const payload = await response.json();
      if (request.controller.signal.aborted || robotJobRequest !== request) return;
      if (!response.ok) throw new Error(payload.error || `HTTP ${response.status}`);
      const timeline = module.createRobotTimeline(payload);
      if (!timeline.totalSteps) throw new Error('当前结果没有可播放的打印路径。');
      robotJob = {
        result: request.result,
        timeline,
        boundaries: new Map(),
        selfEvents: new Map(),
      };
      robotJobProgress.max = module.JOB_PROGRESS_MAX;
      await waitForCollisionScan(request.result);
      if (request.controller.signal.aborted || robotJobRequest !== request) return;
      rebuildJobCollisionEvents(robotJob);
      updateRobotControls();
      await seekRobotJob(0);
    } catch (error) {
      if (!request.controller.signal.aborted) setRobotStatus(error.message, 'error');
    } finally {
      if (robotJobRequest === request) robotJobRequest = undefined;
    }
  }

  async function loadRobotJobLayer(job, entry, signal) {
    if (signal.aborted || robotJob !== job) throw new DOMException('Playback cancelled', 'AbortError');
    const index = entry.layer - 1;
    if (loadedPathLayer !== index || !loadedPathPayload) {
      const query = addPathDisplaySettings(new URLSearchParams({ path_run_id: job.result.path_run_id,
        layer: entry.layer }), job.result.settings);
      const response = await fetch(`/api/toolpaths/layer?${query}`, { signal });
      const layer = await response.json();
      if (signal.aborted || robotJob !== job) throw new DOMException('Playback cancelled', 'AbortError');
      if (!response.ok) throw new Error(layer.error || `HTTP ${response.status}`);
      if (layer.layer !== entry.layer || !Array.isArray(layer.paths)) throw new Error('返回的运动路径层无效。');
      pathPreview.setLayer(layer, { includeIncoming: true });
      pathPreview.setRobotCollisions(
        robotJobCollisionEvents.filter((event) => event.layer === entry.layer));
      loadedPathLayer = index;
      loadedPathPayload = layer;
    }
    if (pathPreview.stepCount !== entry.stepCount) throw new Error('全过程进度与路径层的指令数量不一致。');
    pathProgress.max = entry.stepCount - 1;
    layerMin.value = 0;
    layerMax.value = index;
    applyLayerRange();
    scheduleBackgroundLayers(0, index);
  }

  function showRobotJobStep(step, showMarker = true) {
    pathProgress.value = step;
    setPathProgressMode(true);
    pathCommand.hidden = !showMarker;
    updatePathProgress(false, showMarker);
  }

  async function robotJobBoundary(job, phase, signal, seed) {
    const returning = phase === 'return';
    const entry = returning ? job.timeline.last : job.timeline.first;
    await loadRobotJobLayer(job, entry, signal);
    const step = returning ? entry.stepCount - 1 : 0;
    showRobotJobStep(step, false);
    if (job.boundaries.has(phase) && !seed) return job.boundaries.get(phase);
    const frames = await robot.boundaryFrames(pathPreview.commandAtStep(step), {
      returning, seed, signal, origin: robotPlatformOrigin(),
      approachHeightMm: krlSettings.approach_height_mm,
      approachSpeedPct: krlSettings.approach_ptp_speed_pct,
      travelSpeedMmS: job.result.settings.travel_speed_mm_s,
      tcpZWorldWeight: krlSettings.tcp_z_world_weight,
    });
    if (!signal.aborted && !seed) job.boundaries.set(phase, frames);
    return frames;
  }

  async function seekRobotJob(value) {
    const job = robotJob;
    if (!job || robotJobProgress.disabled) return;
    cancelRobotMotion();
    const controller = new AbortController();
    robotPoseRequest = controller;
    const { signal } = controller;
    const location = showRobotJobProgress(job, value);
    try {
      if (location.layer) {
        await loadRobotJobLayer(job, location.layer, signal);
        if (signal.aborted) return;
        await waitForCollisionScan(job.result);
        if (signal.aborted) return;
        showRobotJobStep(location.step);
        const command = pathPreview.commandAtStep(location.step);
        if (cachedJointLayer(location.layer.layer)) {
          const solution = cachedRobotSolution(location.layer.layer, location.step)
            ?? { reachable: false, error: '该路径点没有可用的逆解。' };
          showRobotPose(solution, robotJobLabel(location));
          return;
        }
        const result = await robot.solve([robotModule.commandTarget(command)], robotPlatformOrigin(), robotSeed,
          signal, krlSettings.tcp_z_world_weight);
        if (!signal.aborted) {
          recordJobSelfCollision(
            result.poses[0], location.layer.layer, location.step, command);
          showRobotPose(result.poses[0], robotJobLabel(location));
        }
      } else if ((location.phase === 'entry' && location.progress === 0)
        || (location.phase === 'return' && location.progress === 1)) {
        const returning = location.phase === 'return';
        await loadRobotJobLayer(job, returning ? job.timeline.last : job.timeline.first, signal);
        if (signal.aborted) return;
        showRobotJobStep(returning ? pathPreview.stepCount - 1 : 0, false);
        showRobotPose({ reachable: true, pose: robot.homePose }, robotJobLabel(location));
      } else {
        const frames = await robotJobBoundary(job, location.phase, signal);
        if (!signal.aborted) showRobotPose(frames[Math.round(location.progress * (frames.length - 1))].solution,
          robotJobLabel(location));
      }
    } catch (error) {
      if (!signal.aborted) setRobotStatus(error.message, 'error');
    } finally {
      if (robotPoseRequest === controller) robotPoseRequest = undefined;
    }
  }

  async function animateRobotFrames(frames, signal, onFrame) {
    let deadline = performance.now();
    for (const frame of frames) {
      deadline += frame.durationMs;
      const delay = deadline - performance.now();
      if (delay > 1) await new Promise((resolve) => window.setTimeout(resolve, delay));
      if (signal.aborted || !onFrame(frame)) return false;
    }
    return true;
  }

  async function playCartesianFrames(frames, signal, onFrame, onSolutions = null) {
    const origin = robotPlatformOrigin();
    while (!signal.aborted) {
      const batch = [];
      for (let item = frames.next(); !item.done; item = frames.next()) {
        batch.push(item.value);
        if (batch.length === 24) break;
      }
      if (!batch.length) break;
      const result = await robot.solve(batch.map((frame) => frame.target), origin, robotSeed, signal,
        krlSettings.tcp_z_world_weight);
      if (signal.aborted) return false;
      const solved = batch.map((frame, index) => ({ ...frame, solution: result.poses[index] }));
      onSolutions?.(solved);
      if (!await animateRobotFrames(solved, signal, onFrame)) return false;
    }
    return !signal.aborted;
  }

  function cachedJointFrames(layerNumber, fromStep, lastStep) {
    const cachedLayer = cachedJointLayer(layerNumber);
    if (!cachedLayer || !robot?.poseFromJoints) return null;
    return (function* frames() {
      const firstJoints = cachedJointsDeg(layerNumber, fromStep);
      if (firstJoints) {
        yield {
          step: fromStep,
          durationMs: 0,
          solution: cachedRobotSolution(layerNumber, fromStep) ?? {
            reachable: true,
            pose: robot.poseFromJoints(firstJoints),
          },
        };
      }
      let previousJoints = firstJoints;
      for (let step = fromStep + 1; step <= lastStep; step += 1) {
        const startJoints = previousJoints ?? cachedJointsDeg(layerNumber, step - 1);
        const endJoints = cachedJointsDeg(layerNumber, step);
        const command = pathPreview.commandAtStep(step);
        const previousCommand = pathPreview.commandAtStep(step - 1);
        if (!startJoints || !endJoints) {
          const pose = startJoints ? robot.poseFromJoints(startJoints) : undefined;
          yield {
            step,
            durationMs: 0,
            solution: {
              reachable: false,
              error: '该路径点没有可用的逆解。',
              ...(pose ? { pose } : {}),
            },
          };
          return;
        }
        previousJoints = endJoints;
        const distance = previousCommand && command
          ? Math.hypot(command.x - previousCommand.x, command.y - previousCommand.y,
            command.z - previousCommand.z)
          : 0;
        const maxJointDelta = Math.max(...endJoints.map((value, index) =>
          Math.abs(value - startJoints[index])));
        const count = Math.max(
          1,
          Math.ceil(distance / 5),
          Math.ceil(maxJointDelta / 6),
        );
        const speed = robotPlaybackSpeed();
        const time = command?.role === 'prime' || command?.role === 'retract'
          ? Math.abs(command.extrusion ?? 0) / 30
          : distance / speed;
        const violations = collisionScanEventMap.get(`${layerNumber}:${step}`)
          ?.self_collisions ?? [];
        const motionWarning = motionEventAt(layerNumber, step);
        for (let index = 1; index <= count; index += 1) {
          const fraction = index / count;
          const joints = endJoints.map((value, jointIndex) => (
            startJoints[jointIndex] + (value - startJoints[jointIndex]) * fraction
          ));
          const final = index === count;
          const pose = robot.poseFromJoints(joints);
          yield {
            step: final ? step : null,
            durationMs: Math.min(150, 1000 * time / count),
            solution: final && violations.length ? {
              reachable: false,
              error: '该路径点会使关节超出限位。',
              pose,
              joint_limit_violations: violations,
              ...(motionWarning ? { motion_warning: motionWarning } : {}),
            } : {
              reachable: true,
              pose,
              ...(final && motionWarning ? { motion_warning: motionWarning } : {}),
            },
          };
        }
      }
    })();
  }

  async function playRobotLayer() {
    if (robotPlayback) {
      stopRobotPlayback();
      setRobotStatus('播放已停止');
      return;
    }
    if (robotPlay.disabled) return;
    robotPoseRequest?.abort();
    const controller = new AbortController();
    robotPlayback = controller;
    updateRobotControls();
    const last = pathPreview.stepCount - 1;
    const start = pathProgress.valueAsNumber >= last ? 0 : pathProgress.valueAsNumber;
    setPathProgressMode(true);
    pathCommand.hidden = false;
    const layerNumber = loadedPathLayer !== undefined ? loadedPathLayer + 1 : undefined;
    const cachedFrames = layerNumber !== undefined
      ? cachedJointFrames(layerNumber, start, last) : null;
    if (cachedFrames) {
      setRobotStatus('正在预览本层路径');
      try {
        const complete = await animateRobotFrames(cachedFrames, controller.signal, (frame) => {
          if (!showRobotPose(frame.solution)) return false;
          if (frame.step !== null) showRobotJobStep(frame.step);
          return true;
        });
        if (complete) setRobotStatus('本层播放完成');
      } catch (error) {
        if (!controller.signal.aborted) setRobotStatus(error.message, 'error');
      } finally {
        if (robotPlayback === controller) stopRobotPlayback();
      }
      return;
    }
    const frames = robotModule.robotFrames(
      pathPreview.commandAtStep, start, last, robotPlaybackSpeed());
    setRobotStatus('正在求解本层路径');
    try {
      const complete = await playCartesianFrames(frames, controller.signal, (frame) => {
        if (!showRobotPose(frame.solution)) return false;
        if (frame.step !== null) showRobotJobStep(frame.step);
        return true;
      }, (solved) => {
        if (loadedPathLayer === undefined) return;
        for (const frame of solved) {
          if (frame.step === null) continue;
          const command = pathPreview.commandAtStep(frame.step);
          recordPathSelfCollision(frame.solution, frame.step, command);
        }
      });
      if (complete) setRobotStatus('本层播放完成');
    } catch (error) {
      if (!controller.signal.aborted) setRobotStatus(error.message, 'error');
    } finally {
      if (robotPlayback === controller) stopRobotPlayback();
    }
  }

  async function playRobotJob() {
    if (robotPlayback) {
      stopRobotPlayback();
      setRobotStatus('播放已停止');
      return;
    }
    if (robotPlay.disabled || !robotJob) return;
    robotPoseRequest?.abort();
    const controller = new AbortController();
    robotPlayback = controller;
    const { signal } = controller;
    const job = robotJob;
    const { timeline } = job;
    const last = Number(robotJobProgress.max);
    let start = robotJobProgress.valueAsNumber >= last ? showRobotJobProgress(job, 0) : job.location;
    start ??= showRobotJobProgress(job, 0);
    updateRobotControls();

    async function playBoundary(phase, from, seed) {
      setRobotStatus(phase === 'entry' ? '正在求解进场动作' : '正在求解回位动作');
      const frames = await robotJobBoundary(job, phase, signal, seed);
      const begin = Math.round(from * (frames.length - 1));
      const sequence = frames.slice(begin).map((frame, index) => ({ ...frame,
        progress: (begin + index) / Math.max(1, frames.length - 1) }));
      return animateRobotFrames(sequence, signal, (frame) => {
        const location = showRobotJobProgress(job, timeline.phaseProgress(phase, frame.progress));
        return showRobotPose(frame.solution, robotJobLabel(location));
      });
    }

    try {
      if (start.phase === 'entry') {
        if (!await playBoundary('entry', start.progress)) return;
        start = timeline.at(timeline.phaseStart(timeline.calibrationSteps ? 'calibration' : 'print'));
      }
      if (start.layer) {
        for (const layer of timeline.layers) {
          if (layer.layer < start.layer.layer) continue;
          if (signal.aborted) return;
          await loadRobotJobLayer(job, layer, signal);
          if (signal.aborted) return;
          const firstStep = layer.layer === start.layer.layer ? start.step : 0;
          showRobotJobStep(firstStep);
          let progress = showRobotJobProgress(job, timeline.progressAt(layer, firstStep), layer, firstStep);
          const cachedFrames = cachedJointFrames(layer.layer, firstStep, layer.stepCount - 1);
          let complete;
          if (cachedFrames) {
            complete = await animateRobotFrames(cachedFrames, signal, (frame) => {
              if (frame.step !== null) {
                showRobotJobStep(frame.step);
                progress = showRobotJobProgress(
                  job, timeline.progressAt(layer, frame.step), layer, frame.step);
              }
              return showRobotPose(frame.solution, robotJobLabel(progress));
            });
          } else {
            const frames = robotModule.robotFrames(
              pathPreview.commandAtStep,
              firstStep,
              layer.stepCount - 1,
              robotPlaybackSpeed(),
            );
            complete = await playCartesianFrames(frames, signal, (frame) => {
              if (frame.step !== null) {
                showRobotJobStep(frame.step);
                progress = showRobotJobProgress(
                  job, timeline.progressAt(layer, frame.step), layer, frame.step);
              }
              return showRobotPose(frame.solution, robotJobLabel(progress));
            }, (solved) => {
              for (const frame of solved) {
                if (frame.step === null) continue;
                const command = pathPreview.commandAtStep(frame.step);
                recordJobSelfCollision(frame.solution, layer.layer, frame.step, command);
              }
            });
          }
          if (!complete) return;
        }
      }
      const returning = start.phase === 'return';
      if (!await playBoundary('return', returning ? start.progress : 0, returning ? undefined : robotSeed)) return;
      setRobotStatus('全过程播放完成');
    } catch (error) {
      if (!signal.aborted) setRobotStatus(error.message, 'error');
    } finally {
      if (robotPlayback === controller) stopRobotPlayback();
    }
  }

  function restoreRobotLayerRange() {
    if (!robotLayerRange) return;
    [layerMin.value, layerMax.value] = robotLayerRange;
    robotLayerRange = undefined;
    applyLayerRange();
  }

  function selectRobotPlayMode() {
    cancelRobotMotion();
    updateRobotControls();
    if (fullRobotMode()) {
      if (pathResult && displayMode !== 'paths') showDisplay('paths');
      void prepareRobotJob();
    } else {
      resetRobotJob();
      pathPreview.setRobotCollisions([]);
      pathCollisionEvents = pathPreview.workpieceCollisionEvents();
      if (loadedPathLayer !== undefined) syncLayerCollisionPreview(loadedPathLayer + 1);
      restoreRobotLayerRange();
      scheduleVisiblePathLayers();
      if (loadedPathLayer === layerMax.valueAsNumber) updatePathProgress();
    }
  }

  function applyDeviceSpeedDefaults(device) {
    const defaults = DEVICE_SPEED_DEFAULTS[device] ?? DEVICE_SPEED_DEFAULTS.printer;
    const speedInputs = [
      [firstLayerSpeedInput, defaults.firstLayer],
      [printSpeedInput, defaults.print],
      [travelSpeedInput, defaults.travel],
      [flowCalibrationSpeedInput, defaults.flowCalibration],
    ];
    let changed = false;
    for (const [input, value] of speedInputs) {
      if (input.valueAsNumber !== value) changed = true;
      input.value = String(value);
    }
    if (robotPlaySpeed.valueAsNumber !== defaults.playback) changed = true;
    robotPlaySpeed.value = String(defaults.playback);
    robotPlaySpeedUserEdited = false;
    if (advancedPrintSettings.flow_calibration_speed_mm_s !== defaults.flowCalibration) {
      changed = true;
      advancedPrintSettings = {
        ...advancedPrintSettings,
        flow_calibration_speed_mm_s: defaults.flowCalibration,
      };
    }
    return changed;
  }

  async function selectPrintDevice() {
    const kuka = robotMode();
    const speedDefaultsChanged = applyDeviceSpeedDefaults(kuka ? 'kuka' : 'printer');
    if (speedDefaultsChanged) {
      if (pathResult) {
        markPathsDirty('打印设备已切换，已载入对应默认速度，请重新生成路径。');
      } else if (sliceRunId) {
        pathStatus.dataset.state = '';
        pathStatus.textContent = kuka
          ? '已载入 KUKA 默认速度，可生成路径。'
          : '已载入普通 3D 打印机默认速度，可生成路径。';
        syncPathControls();
      }
    }
    const desiredWeight = kuka ? krlSettings.tcp_z_world_weight : 1.0;
    if (loadedPathPayload && displayMode === 'paths'
        && loadedPathPayload.tcp_z_world_weight !== desiredWeight) {
      invalidateLoadedPathLayer();
    }
    openKrlSettingsButton.hidden = !kuka;
    krlExportOption.hidden = !kuka;
    krlExportOption.disabled = !kuka;
    if (exportKind.value !== 'slice') exportKind.value = kuka ? 'krl' : 'toolpath';
    tabExport.textContent = kuka ? '导出 KRL' : '导出 G-code';
    exportStatus.textContent = '';
    updateExportSummary();
    cancelRobotMotion();
    robotSeed = undefined;
    robotJoints.hidden = true;
    updateRobotControls();
    if (pathResult && !pathsDirty) void requestCollisionScan(pathResult);
    if (loadedPathPayload && displayMode === 'paths') {
      const fraction = pathProgress.valueAsNumber / Math.max(1, pathPreview.stepCount - 1);
      pathPreview.setLayer(loadedPathPayload, { includeIncoming: robotMode() });
      pathPreview.setRobotCollisions([]);
      pathCollisionEvents = pathPreview.workpieceCollisionEvents();
      syncLayerCollisionPreview(loadedPathLayer + 1);
      pathProgress.max = Math.max(0, pathPreview.stepCount - 1);
      pathProgress.value = Math.round(fraction * Number(pathProgress.max));
    }
    if (!robotMode()) {
      resetRobotJob();
      restoreRobotLayerRange();
      applySceneVisibility();
      updatePrintPlatform();
      updatePathProgress();
      if (!bounds.isEmpty()) fitView(activeView);
      return;
    }
    if (!robot) {
      setRobotStatus('正在加载 KR 10 R1100-2 模型');
      try {
        robotLoad ??= (async () => {
          robotModule = await import('./robot_simulation.js');
          robot = await robotModule.createRobotSimulation({ environmentMap });
          scene.add(robot.group);
        })();
        await robotLoad;
      } catch (error) {
        robotLoad = undefined;
        if (robotMode()) setRobotStatus(`机械臂加载失败。${error.message}`, 'error');
        return;
      }
    }
    if (!robotMode()) return;
    setRobotStatus(pathResult ? '可拖动进度或点击播放' : '生成打印路径后可进行仿真');
    if (pathResult && displayMode !== 'paths') showDisplay('paths');
    applySceneVisibility();
    updatePrintPlatform();
    updatePathProgress();
    if (fullRobotMode()) void prepareRobotJob();
    if (!bounds.isEmpty()) fitView(activeView);
  }

  function applySceneVisibility() {
    const hasTetraWireframe = tetraWireframeGroup.children.length > 0;
    const tetraOnly = tetraWireframeEnabled && hasTetraWireframe;
    const showPaths = !tetraOnly && displayMode === 'paths' && Boolean(pathResult);
    if (robot) robot.group.visible = !tetraOnly && robotMode();
    if (!showPaths && (robotPlayback || robotPoseRequest)) cancelRobotMotion();
    if (!showPaths && robotJobRequest) {
      robotJobRequest.controller.abort();
      robotJobRequest = undefined;
    }
    updateRobotControls();
    model.visible = !tetraOnly
      && (displayMode === 'model' || ((displayMode === 'layers' || showPaths) && ghostModelVisible));
    thermalMesh.visible = !tetraOnly && displayMode === 'heat';
    layerGroup.visible = !tetraOnly && displayMode === 'layers';
    overhangGroup.visible = !tetraOnly
      && displayMode === 'layers'
      && overhangLinesVisible
      && overhangGroup.children.length > 0;
    overhangLinesButton.disabled = overhangReport.dataset.available !== 'true';
    overhangLinesButton.setAttribute('aria-pressed', String(overhangLinesVisible));
    for (const child of layerGroup.children) {
      child.material = child.userData.sliceMaterial;
      child.castShadow = !showPaths;
      child.receiveShadow = !showPaths;
    }
    pathPreview.group.visible = showPaths;
    pathProgressControl.hidden = !showPaths;
    if (showPaths) {
      if (fullRobotMode()) void prepareRobotJob();
      else scheduleVisiblePathLayers();
    } else {
      pathCommand.hidden = true;
      cancelPathLayerRequest();
      cancelPathBackgroundRequest();
    }
    pathOverview.hidden = !showPaths;
    calibrationGuide.visible = showPaths && !calibrationBounds.isEmpty();
    calibrationLegend.hidden = !(pathResult?.stats?.length_mm_by_role?.flow_calibration > 0);
    tetraWireframeGroup.visible = tetraOnly;
    if (tetraOnly || showPaths) surfaceWireframeGroup.visible = false;
    thermalLegend.hidden = !thermalMesh.visible;
    if (!thermalLegend.hidden) legendTitle.textContent = '归一化混合场';
    for (const [name, button] of Object.entries(DISPLAY_BUTTONS)) {
      button.setAttribute('aria-pressed', String(!tetraOnly && displayMode === name));
    }
    ghostModelButton.disabled = tetraOnly || sliceItems.length === 0;
    ghostModelButton.setAttribute('aria-pressed', String(ghostModelVisible));
  }

  function applyModelVisibility() {
    if (!activeModel) return;
    activeModel.object.visible = !retopologyModel && !shellPreview;
    if (shellPreview) shellPreview.visible = !retopologyModel;
    if (retopologyModel) retopologyModel.object.visible = true;
    refreshSurfaceWireframe();
  }

  function clearRetopologyModel({ restoreInfo = true } = {}) {
    if (retopologyModel) {
      model.remove(retopologyModel.object);
      retopologyModel.object.geometry.dispose();
      retopologyModel = undefined;
    }
    removeTetraWireframe();
    applyModelVisibility();
    modelGumball?.refresh();
    if (restoreInfo && activeModel) {
      const current = shellPreviewModel ?? activeModel;
      showModelStats(current, shellPreviewModel ? '加厚壳体' : undefined);
    }
  }

  function setRetopologyModel(retopology, kindLabel) {
    clearRetopologyModel({ restoreInfo: false });
    if (!retopology?.positions?.length || !retopology?.triangles?.length) {
      applyModelVisibility();
      return false;
    }
    const descriptor = createIndexedModel(retopology, material, activeModel.filename);
    descriptor.id = activeModel.id;
    descriptor.url = activeModel.url;
    descriptor.isRetopology = true;
    retopologyModel = descriptor;
    model.add(retopologyModel.object);
    applyModelVisibility();
    showModelStats(retopologyModel, kindLabel, { retopologized: true });
    document.querySelector('#vertex-count').title = `重拓扑前 ${numberFormat.format(activeModel.vertexCount)}`;
    setModelBounds(retopologyModel.bounds, false);
    modelGumball?.refresh();
    return true;
  }

  function removeTetraWireframe({ resetToggle = true } = {}) {
    for (const child of tetraWireframeGroup.children) {
      child.geometry.dispose();
      child.material.dispose();
    }
    tetraWireframeGroup.clear();
    tetraWireframeGroup.visible = false;
    if (resetToggle) tetraWireframeEnabled = false;
    applyWireframe();
  }

  function showTetraWireframe(wireframe) {
    removeTetraWireframe({ resetToggle: false });
    const lines = createTetraWireframe(wireframe);
    tetraWireframeGroup.add(lines);
    tetraWireframeEnabled = true;
    applyWireframe();
    render();
  }

  function showDisplay(mode, refit = false) {
    if (tetraWireframeEnabled) tetraWireframeEnabled = false;
    if (mode === 'paths' && !pathResult) mode = sliceItems.length ? 'layers' : 'model';
    const adjustFraming = !calibrationBounds.isEmpty()
      && (refit || (mode === 'paths') !== (displayMode === 'paths'));
    displayMode = mode;
    modelGumball?.setEnabled(mode === 'model' && Boolean(activeModel));
    modelTransformHint.hidden = !(mode === 'model' && Boolean(activeModel));
    if (mode !== 'model') modelGumball?.hide();
    updatePrintPlatform();
    model.traverse((object) => {
      if (!object.isMesh) return;
      const ghosted = mode === 'layers' || mode === 'paths';
      object.material = ghosted ? ghostMaterial : material;
      object.castShadow = !ghosted;
      object.receiveShadow = true;
    });
    applyModelVisibility();
    applyLayerRange();
    applyWireframe();
    if (adjustFraming) fitView(activeView);
    else render();
    renderCollisionReport();
  }

  function updateRangeControls() {
    const last = Math.max(0, sliceItems.length - 1);
    const lower = Math.min(layerMin.valueAsNumber, last);
    const upper = previousLayerCount < 1 || layerMax.valueAsNumber === previousLayerCount
      ? last : Math.min(layerMax.valueAsNumber, last);
    layerMin.max = String(last);
    layerMax.max = String(last);
    layerMin.value = String(lower);
    layerMax.value = String(upper);
    layerMin.disabled = sliceItems.length < 2;
    layerMax.disabled = sliceItems.length < 2;
    layerControl.hidden = sliceItems.length === 0 || (fullRobotMode() && displayMode === 'paths');
    previousLayerCount = sliceItems.length;
    const anchorIndex = sliceItems.findIndex(({ kind }) => kind === 'anchor');
    layerAnchorMark.style.setProperty('--layer-anchor', last ? `${anchorIndex / last * 100}` : '0%');
    layerAnchorMark.hidden = anchorIndex < 0;
    layerStatus.textContent = sliceItems.length
      ? `共 ${sliceItems.length} 层`
      : '等待结果';
    updateExportSummary();
  }

  function applyLayerRange() {
    const lower = layerMin.valueAsNumber;
    const upper = layerMax.valueAsNumber;
    sliceItems.forEach((item, index) => {
      const visible = lower <= index && index <= upper;
      if (item.mesh) item.mesh.visible = visible;
      if (item.overhangLine) item.overhangLine.visible = visible;
      if (item.projectionMesh) item.projectionMesh.visible = visible;
    });

    const last = Math.max(0, sliceItems.length - 1);
    layerControl.style.setProperty('--layer-low', `${last ? lower / last * 100 : 0}%`);
    layerControl.style.setProperty('--layer-high', `${last ? upper / last * 100 : 100}%`);

    for (const [input, output, label, index] of [
      [layerMin, layerMinValue, layerMinLabel, lower],
      [layerMax, layerMaxValue, layerMaxLabel, upper],
    ]) {
      const layer = sliceItems[index];
      output.textContent = layer ? `${index + 1}层 · ${levelFormat.format(layer.level_mm)}mm` : '—';
      output.title = output.textContent;
      label.textContent = layer ? layerKindLabel(layer.kind) : '—';
      input.setAttribute('aria-valuetext', layer
        ? `第 ${index + 1} 层，${layerKindLabel(layer.kind)} ${levelFormat.format(layer.level_mm)} mm`
        : '无切片');
    }
    if (displayMode === 'paths' && pathResult && !tetraWireframeEnabled) {
      scheduleVisiblePathLayers();
    }
    updateExportSummary();
  }

  function clearOverhangOutlines() {
    for (const child of overhangGroup.children) child.geometry?.dispose();
    overhangGroup.clear();
    overhangLinesButton.disabled = true;
  }

  function buildOverhangOutlines(report) {
    clearOverhangOutlines();
    if (!report || !Array.isArray(report.layers)) return;
    const threshold = Number(
      report.threshold_deg ?? overhangThresholdInput.valueAsNumber ?? 60,
    );
    const colorLut = createOverhangColorLut(threshold);
    for (const outline of report.layers) {
      const geometry = createOverhangOutlineGeometry(outline, report, colorLut);
      if (!geometry) continue;
      const line = new LineSegments2(geometry, overhangMaterial);
      line.name = `overhang-outline-${outline.layer}`;
      line.userData.layer = outline.layer;
      line.renderOrder = 25;
      line.castShadow = false;
      line.receiveShadow = false;
      line.visible = overhangLinesVisible;
      overhangGroup.add(line);
      const item = sliceItems[outline.layer - 1];
      if (item) item.overhangLine = line;
    }
    overhangLinesButton.disabled = overhangGroup.children.length === 0;
  }

  function showOverhangLayer(layerNumber) {
    if (!sliceItems.length) return;
    const index = THREE.MathUtils.clamp(
      Number(layerNumber) - 1,
      0,
      sliceItems.length - 1,
    );
    layerMin.value = String(index);
    layerMax.value = String(index);
    if (displayMode !== 'layers') {
      showDisplay('layers');
      return;
    }
    applyLayerRange();
    render();
  }

  function updateSlices(result) {
    for (const child of layerGroup.children) {
      child.geometry?.dispose();
      child.userData.sliceMaterial.dispose();
    }
    layerGroup.clear();
    clearOverhangOutlines();
    projectionGroup.clear();
    sliceItems = [];

    if (!result) {
      updateRangeControls();
      return;
    }

    for (const layer of result.isosurfaces ?? []) {
      const item = {
        kind: layer.kind,
        level_mm: layer.level_mm,
        mesh: null,
        overhangLine: null,
        projectionMesh: null,
      };
      const indexedGeometry = createIndexedGeometry(layer);
      const geometry = mergeVertices(indexedGeometry, 1e-5);
      indexedGeometry.dispose();
      geometry.computeVertexNormals();
      applyCavityShading(geometry);
      const sliceMaterial = material.clone();
      sliceMaterial.side = THREE.DoubleSide;
      sliceMaterial.polygonOffset = true;
      sliceMaterial.polygonOffsetFactor = meshDepthOffset.polygonOffsetFactor;
      sliceMaterial.polygonOffsetUnits = meshDepthOffset.polygonOffsetUnits;
      attachProjection(sliceMaterial);
      const mesh = new THREE.Mesh(geometry, sliceMaterial);
      mesh.userData.sliceMaterial = sliceMaterial;
      mesh.castShadow = true;
      mesh.receiveShadow = true;
      layerGroup.add(mesh);
      item.mesh = mesh;
      const projectionMesh = new THREE.Mesh(geometry, projectionSourceMaterial);
      projectionMesh.visible = false;
      projectionGroup.add(projectionMesh);
      item.projectionMesh = projectionMesh;
      sliceItems.push(item);
    }
    buildOverhangOutlines(result.overhang);
    updateRangeControls();
    displayLayers.disabled = sliceItems.length === 0;
  }

  function updateOverhangPanelVisibility() {
    const available = overhangReport.dataset.available === 'true';
    overhangLinesButton.disabled = !available;
    overhangLinesButton.setAttribute('aria-pressed', String(overhangLinesVisible));
    overhangReport.hidden = !available || !overhangLinesVisible;
  }

  function renderOverhangReport(report) {
    overhangReportList.replaceChildren();
    if (!report || !Array.isArray(report.layers) || !report.layers.length) {
      overhangReport.dataset.available = 'false';
      overhangReport.removeAttribute('data-state');
      overhangReportDetails.open = false;
      updateOverhangPanelVisibility();
      return;
    }
    overhangReport.dataset.available = 'true';
    const needsSupport = Boolean(report.requires_support);
    const threshold = Number(report.threshold_deg ?? 60);
    const maximum = Number(report.max_overhang_deg ?? 0);
    const thresholdStop = THREE.MathUtils.clamp(threshold / 90 * 100, 0, 100);
    overhangReport.dataset.state = needsSupport ? 'warning' : 'clear';
    overhangColorRamp.style.setProperty('--overhang-threshold-stop', `${thresholdStop}%`);
    overhangColorThreshold.textContent = `${threshold.toFixed(1).replace(/\.0$/, '')}°`;
    overhangReportCount.textContent = needsSupport
      ? `${report.support_layer_count} 层需支撑`
      : '无需支撑';
    overhangReportStatus.textContent = needsSupport
      ? `阈值 ${threshold.toFixed(1)}° · 最大 ${maximum.toFixed(1)}° · 标记层存在超过阈值的悬垂轮廓`
      : `阈值 ${threshold.toFixed(1)}° · 最大 ${maximum.toFixed(1)}°`;
    const exceeded = report.layers.filter((item) => item.support_required);
    overhangReportDetails.hidden = exceeded.length === 0;
    overhangReportDetails.open = exceeded.length > 0;

    for (const item of exceeded) {
      const listItem = document.createElement('li');
      const row = document.createElement('button');
      row.type = 'button';
      row.className = 'overhang-report-item';
      row.dataset.state = 'warning';
      row.dataset.layer = String(item.layer);
      row.setAttribute('aria-label', `显示第 ${item.layer} 层等值面`);
      const label = document.createElement('span');
      label.textContent = `第 ${item.layer} 层 · ${layerKindLabel(item.kind)}`;
      const value = document.createElement('span');
      if (!item.has_outline) value.textContent = '无边界轮廓';
      else {
        value.textContent = `最大 ${Number(item.max_deg).toFixed(1)}° · 超出 ${Number(item.overhang_length_ratio_pct).toFixed(1)}%`;
      }
      row.title = item.has_outline
        ? `P95 ${Number(item.p95_deg).toFixed(1)}° · 超出轮廓 ${Number(item.overhang_length_mm).toFixed(2)} / ${Number(item.outline_length_mm).toFixed(2)} mm`
        : '当前等值面没有边界轮廓。';
      row.addEventListener('click', () => showOverhangLayer(item.layer));
      row.append(label, value);
      listItem.append(row);
      overhangReportList.append(listItem);
    }
    updateOverhangPanelVisibility();
  }

  function updateHeatField(result) {
    const geometry = createIndexedGeometry(result);
    const relativeField = result.relative_slice_field ?? [];
    const uv = new Float32Array(relativeField.length * 2);
    for (let i = 0; i < relativeField.length; i++) {
      const value = relativeField[i] ?? 0;
      uv[2 * i] = (0.5 + value * (RAMP_SIZE - 1)) / RAMP_SIZE;
      uv[2 * i + 1] = 0.5;
    }
    geometry.setAttribute('uv', new THREE.BufferAttribute(uv, 2));
    thermalMesh.geometry.dispose();
    thermalMesh.geometry = geometry;
    displayThermal.disabled = false;
    renderOverhangReport(result.overhang);
    refreshSurfaceWireframe();
  }

  function useModel(next) {
    solveRequest?.abort();
    previewRequest?.abort();
    restoreModelTransformPreview();
    modelGumball?.hide();
    modelTransformHint.textContent = MODEL_TRANSFORM_HINT;
    clearRetopologyModel({ restoreInfo: false });
    if (activeModel) {
      model.remove(activeModel.object);
      activeModel.object.geometry.dispose();
      if (activeModel.url) URL.revokeObjectURL(activeModel.url);
    }
    clearShellPreview();
    activeModel = next;
    resetModelTransformHistory();
    meshSizeUserEdited = false;
    model.add(next.object);
    heatField = undefined;
    clearResults();
    showModelStats(next);
    showTetraStats();
    tetraStatus.dataset.state = '';
    tetraStatus.textContent = '';
    setModelBounds(next.bounds, true);
    syncSliceControls();
    showDisplay('model');
    if (next.isOpen) scheduleShellPreview(0);
    thermalStatus.dataset.state = '';
    thermalStatus.textContent = '请在“切片”页选择计算场。';
    updateComputeEnabled();
  }

  async function loadExample(kind) {
    importRequest?.abort();
    solveRequest?.abort();
    previewRequest?.abort();
    const request = new AbortController();
    importRequest = request;
    importStatus.dataset.state = 'pending';
    importStatus.textContent = kind === 'solid' ? '正在加载封闭示例…' : '正在加载开放示例…';
    try {
      const response = await fetch(`/api/example?kind=${kind}`, { signal: request.signal });
      const data = await response.json();
      if (!response.ok) throw new Error(data.error || `HTTP ${response.status}`);
      if (request.signal.aborted) return;
      const next = createIndexedModel(data, material);
      next.id = data.model_id;
      next.isOpen = data.is_open;
      useModel(next);
      importStatus.dataset.state = 'ready';
      const modelKind = next.isOpen ? '开放网格' : '封闭实体';
      importStatus.textContent = `已加载${modelKind} · ${next.filename} · 去重后 ${numberFormat.format(next.vertexCount)} 顶点`;
    } catch (error) {
      if (request.signal.aborted) return;
      importStatus.dataset.state = 'error';
      importStatus.textContent = `示例加载失败。${error.message}`;
    }
  }

  async function uploadModel(file) {
    importRequest?.abort();
    solveRequest?.abort();
    previewRequest?.abort();
    const request = new AbortController();
    importRequest = request;
    importStatus.dataset.state = 'pending';
    importStatus.textContent = `正在导入 ${file.name}…`;
    try {
      const query = new URLSearchParams({ filename: file.name });
      const response = await fetch(`/api/import-obj?${query}`, {
        method: 'POST',
        headers: { 'Content-Type': 'application/octet-stream' },
        body: file,
        signal: request.signal,
      });
      const data = await response.json();
      if (!response.ok) throw new Error(data.error || `HTTP ${response.status}`);
      if (request.signal.aborted) return;
      const next = createIndexedModel(data, material);
      next.id = data.model_id;
      next.isOpen = data.is_open;
      next.url = URL.createObjectURL(file);
      useModel(next);
      importStatus.dataset.state = 'ready';
      const modelKind = next.isOpen ? '开放网格' : '封闭实体';
      importStatus.textContent = `已导入${modelKind} · ${next.filename} · 去重后 ${numberFormat.format(next.vertexCount)} 顶点`;
    } catch (error) {
      if (request.signal.aborted) return;
      importStatus.dataset.state = 'error';
      importStatus.textContent = `导入失败。${error.message}`;
    }
  }

  async function previewShell() {
    if (!activeModel?.isOpen) return;
    previewRequest?.abort();
    const request = new AbortController();
    previewRequest = request;
    const thickness = thicknessInput.valueAsNumber;
    if (!Number.isFinite(thickness) || thickness <= 0) {
      shellStatus.dataset.state = 'error';
      shellStatus.textContent = '壳体厚度须大于 0。';
      return;
    }
    shellStatus.dataset.state = 'pending';
    shellStatus.textContent = '正在生成加厚壳体…';
    try {
      const query = new URLSearchParams({ model_id: activeModel.id, thickness: thicknessInput.value });
      const response = await fetch(`/api/thicken-preview?${query}`, { signal: request.signal });
      const data = await response.json();
      if (!response.ok) throw new Error(data.error || `HTTP ${response.status}`);
      if (request.signal.aborted) return;

      if (shellPreview) {
        model.remove(shellPreview);
        shellPreview.geometry.dispose();
      }
      const shell = createIndexedModel(data, material, activeModel.filename);
      shell.id = activeModel.id;
      shell.url = activeModel.url;
      shellPreviewModel = shell;
      shellPreview = shell.object;
      shellPreview.visible = true;
      activeModel.object.visible = false;
      model.add(shellPreview);
      clearRetopologyModel({ restoreInfo: false });
      shellConfirmed = true;
      showModelStats(shell, '加厚壳体');
      showTetraStats();
      tetraStatus.dataset.state = '';
      tetraStatus.textContent = '';
      shellStatus.dataset.state = 'ready';
      shellStatus.textContent = `已自动更新 · 厚度 ${levelFormat.format(thickness)} mm`;
      applyRecommendedMeshSize(shell.bounds);
      setModelBounds(shell.bounds, false);
      modelGumball?.refresh();
      if (heatField) {
        clearResults();
        showDisplay('model');
        thermalStatus.textContent = '加厚壳体已更新，请在“切片”页重新计算场。';
      }
      updateComputeEnabled();
    } catch (error) {
      if (request.signal.aborted) return;
      shellStatus.dataset.state = 'error';
      shellStatus.textContent = `加厚预览失败。${error.message}`;
      updateComputeEnabled();
    }
  }

  function scheduleShellPreview(delay = 350) {
    cancelScheduledShellPreview();
    if (!activeModel?.isOpen) return;
    shellConfirmed = false;
    updateComputeEnabled();
    shellPreviewTimer = window.setTimeout(() => {
      shellPreviewTimer = undefined;
      previewShell();
    }, delay);
  }

  async function tetrahedralizeModel() {
    if (!activeModel) return;
    if (activeModel.isOpen && !shellConfirmed) {
      tetraStatus.dataset.state = 'error';
      tetraStatus.textContent = '请先等待加厚壳体更新完成。';
      return;
    }
    const size = meshSize.valueAsNumber;
    if (!Number.isFinite(size) || size <= 0) {
      tetraStatus.dataset.state = 'error';
      tetraStatus.textContent = '目标边长须大于 0。';
      return;
    }

    tetrahedralizeButton.disabled = true;
    tetraStatus.dataset.state = 'pending';
    tetraStatus.textContent = '正在四面体化…';
    try {
      const query = new URLSearchParams({ model_id: activeModel.id, mesh_size: meshSize.value });
      if (activeModel.isOpen) query.set('thickness', thicknessInput.value);
      const response = await fetch(`/api/tetrahedralize?${query}`);
      const data = await response.json();
      if (!response.ok) throw new Error(data.error || `HTTP ${response.status}`);

      const grid = { tetrahedron_count: data.tetrahedron_count, quality: data.quality };
      const kind = activeModel.isOpen
        ? '加厚壳体 · 已四面体化'
        : '实体模型 · 已四面体化';
      const retopologyShown = Boolean(data.retopology)
        && setRetopologyModel(
          data.retopology,
          activeModel.isOpen
            ? '加厚壳体 · 已重拓扑并四面体化'
            : '实体模型 · 已重拓扑并四面体化',
        );
      if (!retopologyShown) {
        clearRetopologyModel({ restoreInfo: false });
        showModelStats(shellPreviewModel ?? activeModel, kind);
      }
      showTetraStats(grid);
      showTetraWireframe(data.wireframe);
      tetraStatus.dataset.state = 'ready';
      const simplification = data.surface_simplified
        ? `表面已自动简化到 ${numberFormat.format(data.surface_triangle_count)} 面 · `
        : '';
      tetraStatus.textContent = `${simplification}已生成 ${numberFormat.format(data.tetrahedron_count)} 个四面体 · 目标边长 ${levelFormat.format(data.mesh_size_mm)} mm`;
      if (heatField) {
        clearResults();
        showDisplay('model');
        thermalStatus.textContent = '四面体网格已更新，请在“切片”页重新计算场。';
      }
      updateComputeEnabled();
    } catch (error) {
      showTetraStats();
      tetraStatus.dataset.state = 'error';
      tetraStatus.textContent = `四面体化失败。${error.message}`;
      updateComputeEnabled();
    }
  }

  function markParametersDirty(message) {
    cancelScheduledLiveUpdate();
    solveRequest?.abort();
    exportField.disabled = true;
    exportStatus.dataset.state = '';
    exportStatus.textContent = '';
    thermalStatus.dataset.state = 'pending';
    thermalStatus.textContent = message;
    markPathsDirty('切片参数已修改，更新切片后可重新生成路径。');
    updateComputeEnabled();
  }

  function cancelScheduledLiveUpdate() {
    if (liveUpdateTimer !== undefined) {
      window.clearTimeout(liveUpdateTimer);
      liveUpdateTimer = undefined;
    }
  }

  function canLiveUpdate() {
    return Boolean(
      heatField
      && activeModel
      && canComputeNow(),
    );
  }

  function scheduleLiveUpdate(delay = 350) {
    cancelScheduledLiveUpdate();
    if (!heatField) return;
    if (!canLiveUpdate()) {
      thermalStatus.dataset.state = 'error';
      thermalStatus.textContent = '参数无效，修正后会自动更新。';
      return;
    }
    liveUpdateTimer = window.setTimeout(() => {
      liveUpdateTimer = undefined;
      if (canLiveUpdate()) calculateHeat({ live: true });
    }, delay);
  }

  async function calculateHeat({ live = false } = {}) {
    cancelScheduledLiveUpdate();
    solveRequest?.abort();
    const request = new AbortController();
    solveRequest = request;
    const previousDisplay = displayMode;
    exportField.disabled = true;
    exportStatus.dataset.state = '';
    exportStatus.textContent = '';
    thermalStatus.dataset.state = 'pending';
    markPathsDirty('正在更新切片…');

    if (!Number.isFinite(firstLayerHeightInput.valueAsNumber) || firstLayerHeightInput.valueAsNumber <= 0) {
      thermalStatus.dataset.state = 'error';
      thermalStatus.textContent = '首层高度须大于 0。';
      return;
    }
    if (!Number.isFinite(spacingInput.valueAsNumber) || spacingInput.valueAsNumber <= 0) {
      thermalStatus.dataset.state = 'error';
      thermalStatus.textContent = '切片间距须大于 0。';
      return;
    }
    if (!Number.isFinite(meshSize.valueAsNumber) || meshSize.valueAsNumber <= 0) {
      thermalStatus.dataset.state = 'error';
      thermalStatus.textContent = '体网格目标边长须大于 0。';
      return;
    }
    if (activeModel?.isOpen && !shellConfirmed) {
      thermalStatus.dataset.state = 'error';
      thermalStatus.textContent = '请先等待加厚壳体自动更新完成。';
      return;
    }

    thermalStatus.dataset.state = 'pending';
    thermalStatus.textContent = live
      ? '正在实时更新四面体场与等值面…'
      : '正在计算四面体场与等值面…';
    try {
      const query = new URLSearchParams({
        mode: 'tetra',
        model_id: activeModel.id,
        height: heightInput.value,
        first_layer_height_mm: firstLayerHeightInput.value,
        spacing: spacingInput.value,
        height_strength: strengthInput.value,
        overhang_threshold_deg: overhangThresholdInput.value,
      });
      query.set('mesh_size', meshSize.value);
      if (activeModel.isOpen) query.set('thickness', thicknessInput.value);
      const response = await fetch(`/api/heat-field?${query}`, { signal: request.signal });
      const result = await response.json();
      if (!response.ok) throw new Error(result.error || `HTTP ${response.status}`);
      if (request.signal.aborted) return;

      heatField = result;
      modelTransformHint.textContent = MODEL_TRANSFORM_HINT;
      resetDerivedFieldVisualOffsets();
      sliceRunOffset = [0, 0, 0];
      sliceRunId = result.slice_run_id;
      discardPaths('可使用当前切片生成路径。');
      if (result.retopology
          && (!retopologyModel || retopologyModel.triangleCount !== result.retopology.triangle_count)) {
        setRetopologyModel(
          result.retopology,
          activeModel.isOpen ? '加厚壳体 · 已重拓扑' : '实体模型 · 已重拓扑',
        );
      }
      updateHeatField(result);
      updateSlices(result);
      if (result.tetra_grid) showTetraStats(result.tetra_grid);
      exportField.disabled = false;
      const spatial = sliceItems.filter(({ kind }) => kind === 'heat').length;
      const planar = sliceItems.length - spatial;
      const anchorFound = sliceItems.some(({ kind }) => kind === 'anchor');
      thermalStatus.dataset.state = 'ready';
      const summary = anchorFound
        ? `起始及下方 ${planar} 层 · 上方 ${spatial} 层`
        : `${sliceItems.length} 层 · 起始平面无交线`;
      thermalStatus.textContent = live ? `已实时更新 · ${summary}` : summary;
      syncPathControls();
      setModelBounds((retopologyModel ?? shellPreviewModel ?? activeModel).bounds, false);
    syncSliceControls();
      updateComputeEnabled();
      showDisplay(live ? previousDisplay : 'layers');
    } catch (error) {
      if (request.signal.aborted) return;
      thermalStatus.dataset.state = 'error';
      thermalStatus.textContent = `${live ? '实时更新' : '切片计算'}失败。${error.message}`;
      syncPathControls();
      updateComputeEnabled();
    }
  }

  function syncPathControls() {
    const alternating = infillPattern.value === 'alternating';
    infillAngleOption.hidden = !alternating;
    infillAngle.disabled = !alternating;
    displayPaths.disabled = !pathResult;
    generatePathsButton.disabled = !sliceRunId || sliceItems.length === 0
      || thermalStatus.dataset.state !== 'ready' || Boolean(pathRequest);
    if (robotMode()) updateRobotControls();
  }

  function updateSlicingProgress(percent, stage, state = 'running') {
    window.clearTimeout(slicingProgressHideTimer);
    slicingProgressHideTimer = undefined;
    const value = THREE.MathUtils.clamp(Number(percent) || 0, 0, 100);
    slicingProgress.hidden = false;
    slicingProgress.dataset.state = state;
    slicingProgressBar.value = value;
    slicingProgressValue.textContent = `${Math.round(value)}%`;
    slicingProgressStage.textContent = stage || '正在生成路径';
    slicingProgressBar.setAttribute('aria-valuetext', `${slicingProgressValue.textContent}，${slicingProgressStage.textContent}`);
    if (state === 'complete') {
      slicingProgressHideTimer = window.setTimeout(() => {
        slicingProgressHideTimer = undefined;
        if (slicingProgress.dataset.state === 'complete') hideSlicingProgress();
      }, 5000);
    }
  }

  function stopPathProgressPoll() {
    if (!pathProgressPoll) return;
    pathProgressPoll.stopped = true;
    window.clearTimeout(pathProgressPoll.timer);
    pathProgressPoll.controller.abort();
    pathProgressPoll = undefined;
  }

  function hideSlicingProgress() {
    stopPathProgressPoll();
    window.clearTimeout(slicingProgressHideTimer);
    slicingProgressHideTimer = undefined;
    slicingProgress.hidden = true;
    slicingProgress.dataset.state = 'idle';
    slicingProgressBar.value = 0;
    slicingProgressValue.textContent = '0%';
    slicingProgressStage.textContent = '准备生成路径';
  }

  function createProgressJobId() {
    if (typeof crypto.randomUUID === 'function') return crypto.randomUUID();
    return `${Date.now()}-${Math.random().toString(36).slice(2)}`;
  }

  function startPathProgressPoll(jobId) {
    stopPathProgressPoll();
    const poll = {
      controller: new AbortController(),
      stopped: false,
      timer: undefined,
    };
    pathProgressPoll = poll;
    const check = async () => {
      if (poll.stopped) return;
      try {
        const query = new URLSearchParams({ job_id: jobId });
        const response = await fetch(`/api/toolpath-progress?${query}`, {
          signal: poll.controller.signal,
          cache: 'no-store',
        });
        if (poll.stopped) return;
        if (response.ok) {
          const state = await response.json();
          if (poll.stopped) return;
          updateSlicingProgress(state.percent, state.stage, state.state);
          if (state.state !== 'running') {
            stopPathProgressPoll();
            return;
          }
        }
      } catch (error) {
        if (error.name === 'AbortError' || poll.stopped) return;
      }
      if (!poll.stopped) {
        poll.timer = window.setTimeout(check, 200);
      }
    };
    poll.timer = window.setTimeout(check, 80);
  }

  function markPathsDirty(message) {
    pathRequest?.abort();
    pathRequest = undefined;
    hideSlicingProgress();
    if (robotPlayback || robotPoseRequest) cancelRobotMotion();
    resetCollisionScanState();
    clearPathCollisionEvents();
    pathsDirty = Boolean(pathResult);
    if (robotJob || robotJobRequest) resetRobotJob();
    pathStatus.dataset.state = '';
    pathStatus.textContent = message;
    syncPathControls();
    updateExportSummary();
    renderCollisionReport();
  }

  function discardPaths(message = '计算切片后可生成路径。') {
    pathResult = undefined;
    robotLayerRange = undefined;
    if (robotJob || robotJobRequest) resetRobotJob();
    cancelPathLayerRequest();
    cancelPathBackgroundRequest();
    resetCollisionScanState();
    clearPathCollisionEvents();
    clearRobotJobCollisionEvents();
    setPathProgressMode(false);
    loadedPathLayer = undefined;
    loadedPathPayload = undefined;
    robotSeed = undefined;
    robotJoints.hidden = true;
    if (robotMode()) {
      cancelRobotMotion();
      if (robot) setRobotStatus('生成打印路径后可进行仿真');
    }
    pathPreview.load();
    pathPreview.group.visible = false;
    pathProgressControl.hidden = true;
    pathCommand.hidden = true;
    pathOverview.hidden = true;
    calibrationGuide.visible = false;
    loadPathOverview();
    markPathsDirty(message);
  }

  function cancelPathLayerRequest() {
    if (!pathLayerRequest) return;
    window.clearTimeout(pathLayerRequest.timer);
    pathLayerRequest.controller.abort();
    pathLayerRequest = undefined;
  }

  function cancelPathBackgroundRequest() {
    if (!pathBackgroundRequest) return;
    window.clearTimeout(pathBackgroundRequest.timer);
    pathBackgroundRequest.controller.abort();
    pathBackgroundRequest = undefined;
  }

  function setPathProgressMode(active) {
    const next = Boolean(active);
    if (pathProgressActive === next) return;
    pathProgressActive = next;
    pathPreview.setBackgroundGray(next);
    if (!next) pathCommand.hidden = true;
  }

  function getPathWorkerPool() {
    if (!pathWorkerPool) {
      const cores = navigator.hardwareConcurrency || 4;
      pathWorkerPool = new PathLayerWorkerPool(Math.min(3, Math.max(1, cores - 2)));
    }
    return pathWorkerPool;
  }

  function scheduleVisiblePathLayers() {
    if (displayMode !== 'paths' || !pathResult || tetraWireframeEnabled || fullRobotMode()) return;
    const lower = layerMin.valueAsNumber;
    const upper = layerMax.valueAsNumber;
    schedulePathLayer(upper);
    scheduleBackgroundLayers(lower, upper);
  }

  function scheduleBackgroundLayers(lower, upper) {
    if (displayMode !== 'paths' || !pathResult || tetraWireframeEnabled) return;
    pathPreview.pruneBackground(lower + 1, upper);
    if (pathBackgroundRequest?.lower === lower && pathBackgroundRequest?.upper === upper) return;
    cancelPathBackgroundRequest();

    const targets = [];
    for (let index = lower; index < upper; index += 1) {
      const layerNumber = index + 1;
      if (!pathPreview.hasBackgroundLayer(layerNumber)) targets.push(layerNumber);
    }
    if (!targets.length) {
      pathPreview.commitBackground();
      scheduleRender();
      return;
    }

    const request = {
      controller: new AbortController(),
      lower,
      upper,
      targets,
    };
    const result = pathResult;
    pathBackgroundRequest = request;
    request.timer = window.setTimeout(() => loadBackgroundLayers(result, request), 80);
  }

  async function loadBackgroundLayers(result, request) {
    const { controller, targets } = request;
    const pool = getPathWorkerPool();
    let cursor = 0;
    let fatalError;
    const stillCurrent = () => pathBackgroundRequest === request && pathResult === result
      && displayMode === 'paths' && !controller.signal.aborted;

    async function worker() {
      while (stillCurrent()) {
        const index = cursor;
        cursor += 1;
        if (index >= targets.length) return;
        const layerNumber = targets[index];
        const query = addPathDisplaySettings(
          new URLSearchParams({ path_run_id: result.path_run_id, layer: layerNumber }),
          result.settings,
        );
        try {
          const payload = await pool.load(`/api/toolpaths/layer?${query}`, controller.signal);
          if (!stillCurrent()) return;
          if (payload.layer !== layerNumber) throw new Error('返回的路径层无效。');
          pathPreview.setBackgroundLayer(payload);
          scheduleRender();
        } catch (error) {
          if (error.name === 'AbortError' || !stillCurrent()) return;
          fatalError = error;
          controller.abort();
          return;
        }
      }
    }

    await Promise.all(Array.from(
      { length: Math.min(pool.size, targets.length) },
      () => worker(),
    ));
    if (pathBackgroundRequest !== request) return;
    pathBackgroundRequest = undefined;
    if (fatalError) {
      if (fatalError.status === 404) {
        discardPaths(fatalError.message || '打印路径已过期，请重新生成。');
        showDisplay('layers');
      } else {
        pathProgressValue.title = fatalError.message;
      }
      return;
    }
    pathPreview.commitBackground();
    scheduleRender();
  }

  function showPathLayerStatus(upper, text) {
    clearPathCollisionEvents();
    pathProgress.max = 0;
    pathProgress.value = 0;
    pathProgress.disabled = true;
    pathProgressValue.textContent = text;
    pathProgress.setAttribute('aria-valuetext', `第 ${upper + 1} 层，${text}`);
    pathProgressControl.style.setProperty('--path-progress', '0%');
  }

  function schedulePathLayer(upper) {
    if (loadedPathLayer === upper || pathLayerRequest?.upper === upper) return;
    setPathProgressMode(false);
    cancelPathLayerRequest();
    if (loadedPathLayer !== undefined) pathPreview.setLayer();
    loadedPathLayer = undefined;
    loadedPathPayload = undefined;
    if (robotMode()) {
      cancelRobotMotion();
      if (robot) setRobotStatus('正在加载本层路径');
    }
    pathCommand.hidden = true;
    pathProgressValue.title = '';
    showPathLayerStatus(upper, '正在加载');
    const request = { controller: new AbortController(), upper };
    const result = pathResult;
    pathLayerRequest = request;
    // Request the final layer selected while dragging, rather than each intermediate value.
    request.timer = window.setTimeout(() => loadPathLayer(result, request), 80);
  }

  function addPathDisplaySettings(query, settings) {
    for (const key of PATH_RENDER_SETTING_KEYS) {
      if (settings[key] !== undefined) query.set(key, settings[key]);
    }
    const weight = robotMode() ? krlSettings.tcp_z_world_weight : 1.0;
    if (weight !== undefined) {
      query.set('tcp_z_world_weight', weight);
    }
    return query;
  }

  function invalidateLoadedPathLayer() {
    cancelPathLayerRequest();
    loadedPathLayer = undefined;
    loadedPathPayload = undefined;
    pathPreview.setLayer();
    pathPreview.setRobotCollisions([]);
    pathCollisionEvents = [];
  }

  async function loadPathLayer(result, request, targetStep = null) {
    const { upper, controller } = request;
    const stillCurrent = () => pathLayerRequest === request && pathResult === result
      && displayMode === 'paths' && layerMax.valueAsNumber === upper && !controller.signal.aborted;
    try {
      const query = addPathDisplaySettings(
        new URLSearchParams({ path_run_id: result.path_run_id, layer: upper + 1 }),
        result.settings,
      );
      const response = await fetch(`/api/toolpaths/layer?${query}`, { signal: controller.signal });
      if (!stillCurrent()) return;
      const layer = await response.json();
      if (!stillCurrent()) return;
      if (response.status === 404) {
        discardPaths(layer.error || '打印路径已过期，请重新生成。');
        showDisplay('layers');
        return;
      }
      if (!response.ok) throw new Error(layer.error || `HTTP ${response.status}`);
      if (layer.layer !== upper + 1 || !Array.isArray(layer.paths)) throw new Error('返回的路径层无效。');
      loadedPathLayer = upper;
      loadedPathPayload = layer;
      pathPreview.setLayer(layer, { includeIncoming: robotMode() });
      pathPreview.setRobotCollisions([]);
      pathCollisionEvents = pathPreview.workpieceCollisionEvents();
      syncLayerCollisionPreview(upper + 1);
      if (targetStep === null) {
        updatePathProgress(true);
      } else {
        pathProgress.max = Math.max(0, pathPreview.stepCount - 1);
        pathProgress.value = Math.min(
          pathProgress.max,
          Math.max(0, Number.isFinite(targetStep) ? targetStep : 0),
        );
        pathCommand.hidden = false;
        updatePathProgress(false);
      }
      render();
    } catch (error) {
      if (!stillCurrent()) return;
      pathPreview.setLayer();
      if (robotMode() && robot) setRobotStatus(error.message, 'error');
      showPathLayerStatus(upper, '加载失败');
      pathProgressValue.title = error.message;
      pathProgress.setAttribute('aria-valuetext', `第 ${upper + 1} 层，${error.message}`);
      render();
    } finally {
      if (pathLayerRequest === request) pathLayerRequest = undefined;
    }
  }

  function updatePathProgress(showComplete = false, showMarker = true) {
    const count = pathPreview.stepCount;
    const last = Math.max(0, count - 1);
    pathProgress.max = last;
    pathProgress.disabled = count < 2;
    if (showComplete) pathProgress.value = last;
    const step = pathProgress.valueAsNumber;
    const command = pathPreview.setProgress(step, showMarker);
    const fraction = count > 1 ? step / last : count;
    const percent = `${Math.round(fraction * 1000) / 10}%`;
    pathProgressValue.textContent = count ? percent : '本层无路径';
    const instruction = command?.index >= 0
      ? `第 ${command.index + 1} 条，共 ${pathPreview.commandCount} 条指令，${command.label}`
      : command?.label ?? '本层没有路径指令';
    pathProgress.setAttribute('aria-valuetext', `第 ${layerMax.valueAsNumber + 1} 层，${instruction}，${percent}`);
    if (!fullRobotMode()) pathProgressControl.style.setProperty('--path-progress', percent);
    if (robotMode()) {
      updateRobotControls();
      positionRobot(command);
    }
  }

  async function generatePaths() {
    if (generatePathsButton.disabled || !pathForm.reportValidity()) return;
    if (robotPlayback || robotPoseRequest) cancelRobotMotion();
    resetCollisionScanState();
    clearPathCollisionEvents();
    clearRobotJobCollisionEvents();
    if (robotJob || robotJobRequest) resetRobotJob();
    cancelPathLayerRequest();
    cancelPathBackgroundRequest();
    setPathProgressMode(false);
    const request = new AbortController();
    pathRequest = request;
    renderCollisionReport();
    const run = sliceRunId;
    const number = (id) => pathForm.querySelector(`#${id}`).valueAsNumber;
    const settings = {
      line_width_mm: number('print-line-width'),
      first_layer_height_mm: heatField.first_layer_height_mm ?? firstLayerHeightInput.valueAsNumber,
      filament_diameter_mm: number('filament-diameter'),
      retraction_length_mm: number('retraction-length'),
      travel_clearance_mm: number('travel-clearance'),
      first_layer_speed_mm_s: number('first-layer-speed'),
      print_speed_mm_s: number('print-speed'),
      travel_speed_mm_s: number('travel-speed'),
      wall_count: number('wall-count'),
      top_solid_layers: number('top-solid-layers'),
      bottom_solid_layers: number('bottom-solid-layers'),
      infill_density_pct: number('infill-density'),
      infill_pattern: infillPattern.value,
      infill_angle_deg: infillAngle.disabled ? 45 : infillAngle.valueAsNumber,
      ...advancedPrintSettings,
    };

    pathStatus.dataset.state = 'pending';
    pathStatus.textContent = '正在生成路径并计算挤出量…';
    const progressJobId = createProgressJobId();
    updateSlicingProgress(0, '准备生成路径');
    startPathProgressPoll(progressJobId);
    syncPathControls();
    updateExportSummary();
    try {
      const response = await fetch('/api/toolpaths', {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({
          job_id: progressJobId,
          slice_run_id: run,
          settings,
          slice_offset_mm: sliceRunOffset,
          storage: 'layered',
          export_metadata: buildExportMetadata(),
        }),
        signal: request.signal,
      });
      const result = await response.json();
      if (!response.ok) throw new Error(result.error || `HTTP ${response.status}`);
      if (request.signal.aborted || run !== sliceRunId) return;

      const pathCount = result.path_count;
      if (!pathCount) throw new Error('当前设置和切片未产生可用路径。');
      if (!result.path_run_id || result.layer_count !== sliceItems.length) throw new Error('打印路径索引无效。');
      cancelPathLayerRequest();
      loadedPathLayer = undefined;
      loadedPathPayload = undefined;
      if (robotMode()) cancelRobotMotion();
      pathResult = result;
      pathsDirty = false;
      pathCommand.hidden = true;
      pathPreview.load(result);
      loadPathOverview(result);
      const firstLayerWarning = result.first_layer_warning;
      const summary = [result.reused_core
        ? `已复用核心路径 · ${numberFormat.format(pathCount)} 条路径`
        : `已生成 ${numberFormat.format(pathCount)} 条路径`];
      const { resolved_volume_mm3: volume, unresolved_segment_count: unresolved } = result.stats;
      if (volume > 0) summary.push(`已计算挤出体积 ${numberFormat.format(volume)} mm³`);
      if (unresolved) summary.push(`${numberFormat.format(unresolved)} 段挤出量待确定`);
      summary.push(...result.warnings.filter((warning) => (
        !warning.includes('个指令节点的工具头夹角')
        && !warning.includes('个指令节点的表面倾角')
      )));
      if (firstLayerWarning) summary.push(`第 ${firstLayerWarning.layer} 层 ${firstLayerWarning.warning}`);
      stopPathProgressPoll();
      updateSlicingProgress(100, '生成完成', 'complete');
      pathStatus.dataset.state = 'ready';
      pathStatus.textContent = summary.join(' · ');
      showDisplay('paths', true);
    } catch (error) {
      if (request.signal.aborted) {
        hideSlicingProgress();
        return;
      }
      stopPathProgressPoll();
      updateSlicingProgress(
        slicingProgressBar.value,
        `生成失败：${error.message}`,
        'error',
      );
      pathStatus.dataset.state = 'error';
      pathStatus.textContent = `生成失败。${error.message}`;
    } finally {
      if (pathRequest === request) {
        pathRequest = undefined;
        syncPathControls();
        updateExportSummary();
        void requestCollisionScan(pathResult);
        if (fullRobotMode()) void prepareRobotJob();
      }
    }
  }

  function updateExportSummary() {
    const format = PATH_EXPORT_FORMATS[exportKind.value];
    const printingPaths = Boolean(format);
    const hasSlices = Boolean(heatField && sliceItems.length && thermalStatus.dataset.state === 'ready');
    const hasPaths = Boolean(pathResult && !pathsDirty && !pathRequest);
    exportRangeField.hidden = printingPaths;
    exportField.textContent = `导出 ${format?.label ?? 'JSON'}`;
    exportField.disabled = exportPending || !hasSlices || (printingPaths && !hasPaths);
    if (printingPaths) {
      if (!hasSlices || !hasPaths) {
        exportSummary.textContent = `生成打印路径后可导出 ${format.label}。`;
        return;
      }
      const notes = [`全部 ${pathResult.layer_count} 层 · 线宽 ${pathResult.settings.line_width_mm} mm`];
      if (format.key === 'krl') {
        const extrusionNote = krlSettings.extruder_mode === 'position'
          ? (
              `位置脉冲模式 · 挤出 ANOUT${krlSettings.extruder_analog_output}`
              + ` / 触发 OUT${krlSettings.extruder_trigger_output}`
            )
          : `挤出模式 ${krlSettings.extruder_mode}`;
        notes.push(`工作平台 ${krlSettings.base_index} · 工具 ${krlSettings.tool_index} · TCP Z 权重 ${krlSettings.tcp_z_world_weight}`);
        notes.push(extrusionNote);
      } else if (pathResult.commands?.nonvertical_tool_axis) {
        notes.push('路径含倾斜喷嘴姿态。P1S 使用固定喷嘴轴，机械臂需对姿态注释做后处理。');
      }
      exportSummary.textContent = notes.join('。');
      return;
    }
    if (!hasSlices) {
      exportSummary.textContent = '计算切片后可导出。';
      return;
    }
    const lower = layerMin.valueAsNumber;
    const upper = layerMax.valueAsNumber;
    const count = exportRange.value === 'current' ? upper - lower + 1 : sliceItems.length;
    exportSummary.textContent = `将写入 ${count} 层 · 等值面 · 高度 ${heatField.height_mm} mm · 间距 ${heatField.spacing_mm ?? '—'} mm · 权重 ${heatField.height_strength ?? 0}`;
  }

  function buildExportMetadata() {
    const size = activeModel.bounds.getSize(new THREE.Vector3());
    return {
      application: 'heat-field-slicer',
      version: 2,
      slice_run_id: sliceRunId,
      model: {
        filename: activeModel.filename,
        model_id: activeModel.id,
        vertex_count: activeModel.vertexCount,
        original_vertex_count: activeModel.originalVertexCount ?? null,
        triangle_count: activeModel.triangleCount,
        is_open: activeModel.isOpen,
        bounds_mm: { x: Number(size.x.toFixed(4)), y: Number(size.y.toFixed(4)), z: Number(size.z.toFixed(4)) },
      },
      result_type: 'surface',
      parameters: {
        mode: heatField.mode,
        heat_height_mm: heatField.height_mm,
        first_layer_height_mm: heatField.first_layer_height_mm,
        slice_spacing_mm: heatField.spacing_mm ?? null,
        overhang_threshold_deg: heatField.overhang?.threshold_deg ?? null,
        height_strength: heatField.height_strength ?? null,
        mesh_size_mm: heatField.tetra_grid?.mesh_size_mm ?? null,
        shell_thickness_mm: heatField.shell_thickness_mm ?? null,
        coordinate_system: heatField.coordinate_system ?? 'right_handed_z_up',
        height_axis: heatField.height_axis ?? 'Z',
        base_z_mm: heatField.base_z_mm ?? null,
        units: 'mm',
      },
    };
  }

  function buildExportPayload(range) {
    const first = range.first_layer;
    const layers = sliceItems.slice(first - 1, range.last_layer).map((item, offset) => {
      const layerNumber = first + offset;
      const common = {
        layer: layerNumber,
        slice_run_id: sliceRunId,
        kind: item.kind,
        label: layerKindLabel(item.kind),
        level_mm: item.level_mm,
      };
      const sourceLayer = heatField.isosurfaces?.[layerNumber - 1] ?? {};
      return { ...common, positions: sourceLayer.positions ?? [], triangles: sourceLayer.triangles ?? [] };
    });
    return {
      ...buildExportMetadata(),
      overhang_analysis: heatField.overhang ?? null,
      exported_at: new Date().toISOString(),
      exported_range: range,
      layers,
    };
  }

  async function exportResult() {
    if (exportField.disabled) return;
    const format = PATH_EXPORT_FORMATS[exportKind.value];
    const printingPaths = Boolean(format);
    const exportingKrl = format?.key === 'krl';
    const mode = printingPaths ? 'all' : exportRange.value;
    const first = mode === 'current' ? layerMin.valueAsNumber + 1 : 1;
    const last = mode === 'current' ? layerMax.valueAsNumber + 1 : sliceItems.length;
    const count = last - first + 1;
    const base = activeModel.filename.replace(/\.obj$/i, '');
    const rangeName = mode === 'current' ? `_layers${first}-${last}` : '_all';
    const filename = printingPaths
      ? `${base}${format.extension}`
      : `${base}_isosurfaces${rangeName}_h${heatField.height_mm}mm_s${heatField.spacing_mm ?? 0}mm_w${heatField.height_strength ?? 0}.json`;

    try {
      const link = document.createElement('a');
      link.download = exportingKrl ? '' : filename;
      if (printingPaths) {
        const result = pathResult;
        const machineSettings = exportingKrl
          ? JSON.stringify(machineKrlSettings(krlSettings))
          : '';
        const stillCurrent = () => PATH_EXPORT_FORMATS[exportKind.value] === format && pathResult === result
          && !pathsDirty
          && (!exportingKrl
            || JSON.stringify(machineKrlSettings(krlSettings)) === machineSettings);
        const query = addPathDisplaySettings(new URLSearchParams({
          path_run_id: result.path_run_id,
          first_layer: first,
          last_layer: last,
          range_mode: mode,
          filename,
          format: format.key,
        }), result.settings);
        if (exportingKrl) query.set('krl_settings', machineSettings);
        exportPending = true;
        updateExportSummary();
        exportStatus.dataset.state = 'pending';
        exportStatus.textContent = `正在检查 ${format.label} 路径…`;
        link.href = `/api/toolpaths/export?${query}`;
        const check = await fetch(link.href, { method: 'HEAD', cache: 'no-store' });
        if (!stillCurrent()) return;
        if (!check.ok) {
          const detail = await fetch(link.href, { cache: 'no-store' });
          if (!detail.ok) {
            const result = await detail.json().catch(() => ({}));
            throw new Error(result.error || `HTTP ${detail.status}`);
          }
          await detail.body?.cancel();
          throw new Error(`HTTP ${check.status}`);
        }
        const validDownload = exportingKrl ? check.headers.get('X-Toolpath-Format') === 'krl'
          : check.headers.get('Content-Type')?.startsWith('text/plain');
        if (!validDownload) {
          throw new Error(`当前服务未返回 ${format.label} 下载。`);
        }
        // Let the browser save the response directly, including large jobs.
        link.textContent = `重新下载 ${format.label}`;
        link.addEventListener('click', (event) => {
          if (stillCurrent()) return;
          event.preventDefault();
          exportStatus.dataset.state = 'error';
          exportStatus.textContent = '路径或导出设置已修改，请重新导出。';
        });
        exportStatus.dataset.state = 'ready';
        exportStatus.replaceChildren(`已请求下载 ${count} 层 ${format.label}。`, link);
        link.click();
      } else {
        const payload = buildExportPayload({ mode, first_layer: first, last_layer: last, layer_count: count });
        const file = new Blob([JSON.stringify(payload, null, 2)], { type: 'application/json' });
        link.href = URL.createObjectURL(file);
        link.click();
        window.setTimeout(() => URL.revokeObjectURL(link.href), 1000);
        exportStatus.dataset.state = 'ready';
        exportStatus.textContent = `已导出 ${count} 层。`;
      }
    } catch (error) {
      exportStatus.dataset.state = 'error';
      exportStatus.textContent = `导出失败。${error.message}`;
    } finally {
      exportPending = false;
      updateExportSummary();
    }
  }

  const modelSelectionRaycaster = new THREE.Raycaster();
  const modelSelectionPointer = new THREE.Vector2();
  let modelSelectionStart;

  function selectModelAtPointer(event) {
    if (displayMode !== 'model' || !activeModel || modelTransformBusy) return;
    const descriptor = displayedModelDescriptor();
    if (!descriptor) return;
    const rect = canvas.getBoundingClientRect();
    modelSelectionPointer.set(
      (event.clientX - rect.left) / rect.width * 2 - 1,
      -(event.clientY - rect.top) / rect.height * 2 + 1,
    );
    modelSelectionRaycaster.setFromCamera(modelSelectionPointer, camera);
    const hit = modelSelectionRaycaster.intersectObject(descriptor.object, true).length > 0;
    if (hit) modelGumball?.show();
    else modelGumball?.hide();
  }

  canvas.addEventListener('pointerdown', (event) => {
    if (event.button !== 0 || displayMode !== 'model') {
      modelSelectionStart = undefined;
      return;
    }
    modelSelectionStart = {
      x: event.clientX,
      y: event.clientY,
      pointerId: event.pointerId,
    };
  });
  canvas.addEventListener('pointerup', (event) => {
    const start = modelSelectionStart;
    modelSelectionStart = undefined;
    if (
      !start
      || start.pointerId !== event.pointerId
      || Math.hypot(event.clientX - start.x, event.clientY - start.y) > 5
    ) return;
    selectModelAtPointer(event);
  });

  resize();
  new ResizeObserver(resize).observe(viewport);

  controls.addEventListener('change', () => {
    if (applyingView) return;
    selectView(null);
    scheduleRender();
  });
  controls.addEventListener('start', () => {
    setCameraInteraction(true);
  });
  controls.addEventListener('end', () => {
    setCameraInteraction(false);
  });

  for (const button of views.keys()) {
    button.addEventListener('click', () => fitView(button));
    button.disabled = false;
  }

  wireframeButton.addEventListener('click', () => {
    surfaceWireframeEnabled = !surfaceWireframeEnabled;
    applyWireframe();
    refreshSurfaceWireframe();
    render();
  });

  ghostModelButton.addEventListener('click', () => {
    if (!sliceItems.length) return;
    ghostModelVisible = !ghostModelVisible;
    refreshSurfaceWireframe();
    applySceneVisibility();
    render();
  });

  tetraWireframeButton.addEventListener('click', () => {
    if (!tetraWireframeGroup.children.length) return;
    tetraWireframeEnabled = !tetraWireframeEnabled;
    refreshSurfaceWireframe();
    applyWireframe();
    render();
  });

  overhangLinesButton.addEventListener('click', () => {
    overhangLinesVisible = !overhangLinesVisible;
    applySceneVisibility();
    updateOverhangPanelVisibility();
    render();
  });

  gridButton.addEventListener('click', () => {
    grid.visible = !grid.visible;
    gridButton.setAttribute('aria-pressed', String(grid.visible));
    render();
  });

  window.addEventListener('keydown', (event) => {
    if (!(event.metaKey || event.ctrlKey) || event.altKey || event.repeat
        || event.key.toLowerCase() !== 'z') return;
    const target = event.target;
    if (target instanceof HTMLElement && (
      target.isContentEditable
      || target.tagName === 'INPUT'
      || target.tagName === 'TEXTAREA'
      || target.tagName === 'SELECT'
    )) return;
    if (document.querySelector('dialog[open]')) return;
    const stack = event.shiftKey ? modelTransformRedo : modelTransformHistory;
    if (!stack.length || modelTransformBusy) return;
    event.preventDefault();
    if (event.shiftKey) void redoModelTransform();
    else void undoModelTransform();
  });

  themeToggle.addEventListener('click', () => {
    if (!gridDimensions.visible) return;
    updateGridDimensions();
    render();
  });

  wireframeButton.disabled = false;
  gridButton.disabled = false;
  displayModel.disabled = false;
  message.hidden = true;
  orientation.hidden = false;
  viewport.setAttribute('aria-busy', 'false');

  for (const [key, tab] of tabs) {
    tab.addEventListener('click', () => selectTab(key));
  }
  for (const [index, [, tab]] of tabs.entries()) {
    tab.addEventListener('keydown', (event) => {
      if (event.key !== 'ArrowLeft' && event.key !== 'ArrowRight') return;
      event.preventDefault();
      const offset = event.key === 'ArrowRight' ? 1 : -1;
      const next = tabs[(index + offset + tabs.length) % tabs.length];
      selectTab(next[0]);
      next[1].focus();
    });
  }

  thermalForm.addEventListener('submit', (event) => {
    event.preventDefault();
    calculateHeat();
  });
  thermalForm.addEventListener('input', (event) => {
    strengthValue.textContent = strengthInput.valueAsNumber.toFixed(2);
    const hasResult = Boolean(heatField);
    markParametersDirty(hasResult ? '参数已修改，正在准备实时更新…' : '参数已修改，计算场后自动实时更新。');
    if (hasResult) scheduleLiveUpdate(event.target === strengthInput ? 120 : 350);
  });

  pathForm.addEventListener('submit', (event) => {
    event.preventDefault();
    generatePaths();
  });
  pathForm.addEventListener('input', () => {
    markPathsDirty(sliceRunId ? '路径参数已修改，点击“生成路径”更新。' : '计算切片后可生成路径。');
  });
  openPrintSettingsButton.addEventListener('click', () => {
    for (const [name, value] of Object.entries(advancedPrintSettings)) {
      const input = advancedPrintForm.elements.namedItem(name);
      if (input.type === 'checkbox') input.checked = value;
      else input.value = value;
    }
    printSettingsDialog.showModal();
  });
  cancelPrintSettingsButton.addEventListener('click', () => printSettingsDialog.close());
  advancedPrintForm.addEventListener('submit', (event) => {
    event.preventDefault();
    const next = readAdvancedPrintSettings();
    printSettingsDialog.close();
    storeFormSettings(ADVANCED_PRINT_SETTINGS_STORAGE_KEY, next);
    if (Object.entries(next).every(([name, value]) => value === advancedPrintSettings[name])) return;
    advancedPrintSettings = next;
    markPathsDirty(sliceRunId ? '打印设置已应用，点击“生成路径”更新。' : '打印设置已应用，计算切片后可生成路径。');
    updatePrintPlatform();
    scheduleRender();
  });
  collisionReportTitle.addEventListener('click', () => {
    selectCollisionReportTab('collision');
  });
  motionReportTab.addEventListener('click', () => {
    selectCollisionReportTab('motion');
  });
  motionOptimizeButton.addEventListener('click', () => {
    void startMotionOptimize();
  });
  motionOptimizeCancel.addEventListener('click', () => {
    void cancelMotionOptimization();
  });
  openKrlSettingsButton.addEventListener('click', () => {
    for (const [name, value] of Object.entries(krlSettings)) {
      krlSettingsForm.elements.namedItem(name).value = value;
    }
    krlSettingsDialog.showModal();
  });
  cancelKrlSettingsButton.addEventListener('click', () => krlSettingsDialog.close());
  krlSettingsForm.addEventListener('submit', (event) => {
    event.preventDefault();
    const next = readKrlSettings();
    krlSettingsDialog.close();
    storeFormSettings(KRL_SETTINGS_STORAGE_KEY, next);
    if (Object.entries(next).every(([name, value]) => value === krlSettings[name])) return;
    const collisionWeightChanged = next.tcp_z_world_weight !== krlSettings.tcp_z_world_weight;
    const collisionThresholdChanged = (
      next.joint_jump_threshold_deg !== krlSettings.joint_jump_threshold_deg
      || next.a4_a6_reversal_threshold_deg
        !== krlSettings.a4_a6_reversal_threshold_deg
    );
    krlSettings = next;
    if (robotJob) {
      if (collisionWeightChanged) {
        cancelRobotMotion();
        robotJob.boundaries.clear();
        invalidateLoadedPathLayer();
        robotJob.selfEvents = new Map();
        robotJobCollisionEvents = [];
        rebuildJobCollisionEvents(robotJob);
        void seekRobotJob(robotJobProgress.valueAsNumber);
      }
    } else if (robotMode() && !pathsDirty && displayMode === 'paths') {
      if (collisionWeightChanged) {
        invalidateLoadedPathLayer();
        schedulePathLayer(layerMax.valueAsNumber);
        const command = pathPreview.commandAtStep(pathProgress.valueAsNumber);
        if (command) void positionRobot(command);
      }
    }
    if ((collisionWeightChanged || collisionThresholdChanged)
        && pathResult && !pathsDirty) {
      void requestCollisionScan(pathResult);
    }
    exportStatus.textContent = '';
    updateExportSummary();
  });
  printDevice.addEventListener('change', selectPrintDevice);
  robotPlayMode.addEventListener('change', selectRobotPlayMode);
  printSpeedInput.addEventListener('input', () => {
    if (!robotPlaySpeedUserEdited && Number.isFinite(printSpeedInput.valueAsNumber)) {
      robotPlaySpeed.value = printSpeedInput.value;
    }
    updateRobotControls();
  });
  robotPlaySpeed.addEventListener('input', () => {
    robotPlaySpeedUserEdited = true;
    updateRobotControls();
  });
  robotPlay.addEventListener('click', () => (fullRobotMode() ? playRobotJob() : playRobotLayer()));
  robotJobProgress.addEventListener('input', () => seekRobotJob(robotJobProgress.valueAsNumber));
  for (const button of robotStageButtons) {
    button.addEventListener('click', () => seekRobotJob(robotJob.timeline.phaseStart(button.dataset.robotStage)));
  }
  pathProgress.addEventListener('input', () => {
    if (fullRobotMode()) return;
    if (robotPlayback) stopRobotPlayback();
    setPathProgressMode(true);
    pathCommand.hidden = false;
    updatePathProgress();
    render();
  });
  pathCommandToggle.addEventListener('click', () => {
    setPathCommandCollapsed(pathCommand.dataset.collapsed !== 'true');
  });
  pathCommand.addEventListener('wheel', (event) => {
    if (fullRobotMode() || event.shiftKey || event.ctrlKey || event.metaKey || !event.deltaY
        || Math.abs(event.deltaX) > Math.abs(event.deltaY) || pathProgress.disabled) return;
    event.preventDefault();
    const current = pathProgress.valueAsNumber;
    const step = THREE.MathUtils.clamp(current + Math.sign(event.deltaY), 0, Number(pathProgress.max));
    if (step === current) return;
    pathProgress.value = step;
    pathProgress.dispatchEvent(new Event('input'));
  }, { passive: false });

  computeFieldButton.addEventListener('click', () => calculateHeat());

  thicknessInput.addEventListener('input', () => {
    previewRequest?.abort();
    cancelScheduledShellPreview();
    clearRetopologyModel();
    shellConfirmed = false;
    shellStatus.dataset.state = 'pending';
    shellStatus.textContent = '厚度已修改，正在自动更新壳体…';
    cancelScheduledLiveUpdate();
    solveRequest?.abort();
    exportField.disabled = true;
    thermalStatus.dataset.state = 'pending';
    thermalStatus.textContent = '壳体厚度已修改，正在自动更新模型…';
    markPathsDirty('壳体厚度已修改，更新切片后可重新生成路径。');
    updateComputeEnabled();
    scheduleShellPreview(350);
  });

  meshSize.addEventListener('input', () => {
    meshSizeUserEdited = true;
    clearRetopologyModel();
    showTetraStats();
    if (activeModel) {
      document.querySelector('#mesh-kind').textContent = activeModel.isOpen ? '加厚壳体' : '实体模型';
    }
    tetraStatus.dataset.state = 'pending';
    tetraStatus.textContent = '目标边长已修改，点击“四面体化”更新网格。';
    if (heatField) markParametersDirty('目标边长已修改，请先重新四面体化，再重新计算场。');
    updateComputeEnabled();
  });
  tetrahedralizeButton.addEventListener('click', tetrahedralizeModel);

  modelModeMenu.addEventListener('click', (event) => {
    if (event.target.closest?.('button')) modelModeMenu.open = false;
  });
  document.addEventListener('pointerdown', (event) => {
    if (modelModeMenu.open && !modelModeMenu.contains(event.target)) modelModeMenu.open = false;
  });

  importFile.addEventListener('change', () => {
    const [file] = importFile.files;
    importFile.value = '';
    if (file) uploadModel(file);
  });
  exampleSolid.addEventListener('click', () => loadExample('solid'));
  exampleOpen.addEventListener('click', () => loadExample('surface'));

  exportKind.addEventListener('change', updateExportSummary);
  exportRange.addEventListener('change', updateExportSummary);
  exportField.addEventListener('click', exportResult);

  for (const [mode, button] of Object.entries(DISPLAY_BUTTONS)) {
    button.addEventListener('click', () => {
      showDisplay(mode);
      if (mode === 'model') modelGumball?.show();
    });
  }
  for (const handle of [layerMin, layerMax]) {
    handle.addEventListener('input', () => {
      setPathProgressMode(false);
      pathCommand.hidden = true;
      if (layerMin.valueAsNumber > layerMax.valueAsNumber) {
        handle.value = handle === layerMin ? layerMax.value : layerMin.value;
      }
      if (rangeFrame === undefined) {
        rangeFrame = requestAnimationFrame(() => {
          rangeFrame = undefined;
          applyLayerRange();
          render();
        });
      }
    });
  }

  selectTab('import');
  syncSliceControls();
  syncPathControls();
  updateComputeEnabled();
  await loadExample('solid');
}

start().catch((error) => showError('无法加载模型。', error));
