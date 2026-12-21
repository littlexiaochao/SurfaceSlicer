import * as THREE from 'three';

const AXIS_NAMES = ['x', 'y', 'z'];
const AXIS_VECTORS = {
  x: new THREE.Vector3(1, 0, 0),
  y: new THREE.Vector3(0, 1, 0),
  z: new THREE.Vector3(0, 0, 1),
};
const AXIS_COLORS = {
  x: 0xf05b61,
  y: 0x55c96b,
  z: 0x5a9cff,
};
const AXIS_LABELS = { x: 'X', y: 'Y', z: 'Z' };
const OPPOSITE_AXIS = {
  x: new THREE.Vector3(-1, 0, 0),
  y: new THREE.Vector3(0, -1, 0),
  z: new THREE.Vector3(0, 0, -1),
};
const ARC_BASES = {
  x: [AXIS_VECTORS.y, AXIS_VECTORS.z],
  y: [AXIS_VECTORS.z, AXIS_VECTORS.x],
  z: [AXIS_VECTORS.x, AXIS_VECTORS.y],
};
const UP = new THREE.Vector3(0, 1, 0);
const FORWARD = new THREE.Vector3(0, 0, 1);
const WHITE = new THREE.Color(0xffffff);
const IDENTITY = new THREE.Matrix4();
const POINTER_LIMIT_PX = 4;

function createLabelSprite(text, color) {
  const image = document.createElement('canvas');
  image.width = 64;
  image.height = 64;
  const context = image.getContext('2d');
  context.font = '700 42px ui-sans-serif, sans-serif';
  context.textAlign = 'center';
  context.textBaseline = 'middle';
  context.lineWidth = 5;
  context.strokeStyle = '#09121b';
  context.strokeText(text, 32, 34);
  context.fillStyle = `#${color.toString(16).padStart(6, '0')}`;
  context.fillText(text, 32, 34);
  const texture = new THREE.CanvasTexture(image);
  texture.colorSpace = THREE.SRGBColorSpace;
  const sprite = new THREE.Sprite(new THREE.SpriteMaterial({
    map: texture,
    transparent: true,
    depthTest: false,
    depthWrite: false,
    toneMapped: false,
  }));
  sprite.scale.setScalar(0.34);
  sprite.renderOrder = 1010;
  return sprite;
}

function createHandleMaterial(color) {
  return new THREE.MeshBasicMaterial({
    color,
    transparent: true,
    opacity: 0.96,
    depthTest: false,
    depthWrite: false,
    toneMapped: false,
  });
}

function createPickerMaterial() {
  return new THREE.MeshBasicMaterial({
    transparent: true,
    opacity: 0,
    depthTest: false,
    depthWrite: false,
    colorWrite: false,
  });
}

function createGumball(scene) {
  const group = new THREE.Group();
  group.name = 'model-transform-gumball';
  group.visible = false;
  group.renderOrder = 1000;
  const pickers = [];
  const handles = [];

  for (const axisName of AXIS_NAMES) {
    const axis = AXIS_VECTORS[axisName];
    const opposite = OPPOSITE_AXIS[axisName];
    const color = AXIS_COLORS[axisName];
    const arrowMaterial = createHandleMaterial(color);
    const scaleMaterial = createHandleMaterial(color);
    const rotationMaterial = createHandleMaterial(color);
    const arrowPickerMaterial = createPickerMaterial();
    const scalePickerMaterial = createPickerMaterial();
    const rotationPickerMaterial = createPickerMaterial();
    const axisQuaternion = new THREE.Quaternion().setFromUnitVectors(UP, axis);
    const circleQuaternion = new THREE.Quaternion().setFromUnitVectors(FORWARD, axis);

    const moveHandle = {
      kind: 'move',
      axis: axisName,
      materials: [arrowMaterial],
      pickers: [],
    };
    const shaftStart = 0.16;
    const shaftEnd = 1.22;
    const shaft = new THREE.Mesh(
      new THREE.CylinderGeometry(0.022, 0.022, shaftEnd - shaftStart, 12),
      arrowMaterial,
    );
    shaft.quaternion.copy(axisQuaternion);
    shaft.position.copy(axis).multiplyScalar((shaftStart + shaftEnd) / 2);
    shaft.renderOrder = 1001;
    const tip = new THREE.Mesh(
      new THREE.ConeGeometry(0.115, 0.34, 18),
      arrowMaterial,
    );
    tip.quaternion.copy(axisQuaternion);
    tip.position.copy(axis).multiplyScalar(1.4);
    tip.renderOrder = 1001;
    const arrowPicker = new THREE.Mesh(
      new THREE.CylinderGeometry(0.14, 0.14, 1.48, 10),
      arrowPickerMaterial,
    );
    arrowPicker.quaternion.copy(axisQuaternion);
    arrowPicker.position.copy(axis).multiplyScalar(0.86);
    arrowPicker.userData.handle = moveHandle;
    moveHandle.pickers.push(arrowPicker);
    pickers.push(arrowPicker);

    const scaleHandle = {
      kind: 'scale',
      axis: axisName,
      materials: [scaleMaterial],
      pickers: [],
    };
    const dashedGeometry = new THREE.BufferGeometry().setFromPoints([
      opposite.clone().multiplyScalar(0.14),
      opposite.clone().multiplyScalar(1.16),
    ]);
    const dashedMaterial = new THREE.LineDashedMaterial({
      color,
      transparent: true,
      opacity: 0.86,
      dashSize: 0.09,
      gapSize: 0.055,
      depthTest: false,
      depthWrite: false,
      toneMapped: false,
    });
    const dashedLine = new THREE.Line(dashedGeometry, dashedMaterial);
    dashedLine.computeLineDistances();
    dashedLine.renderOrder = 1001;
    scaleHandle.materials.push(dashedMaterial);
    const ring = new THREE.Mesh(
      new THREE.TorusGeometry(0.15, 0.035, 10, 40),
      scaleMaterial,
    );
    ring.quaternion.copy(circleQuaternion);
    ring.position.copy(opposite).multiplyScalar(1.32);
    ring.renderOrder = 1001;
    const scalePicker = new THREE.Mesh(
      new THREE.TorusGeometry(0.17, 0.11, 8, 28),
      scalePickerMaterial,
    );
    scalePicker.quaternion.copy(circleQuaternion);
    scalePicker.position.copy(opposite).multiplyScalar(1.32);
    scalePicker.userData.handle = scaleHandle;
    scaleHandle.pickers.push(scalePicker);
    pickers.push(scalePicker);

    const rotateHandle = {
      kind: 'rotate',
      axis: axisName,
      materials: [rotationMaterial],
      pickers: [],
    };
    const [firstAxis, secondAxis] = ARC_BASES[axisName];
    const arcPoints = [];
    for (let index = 0; index <= 20; index += 1) {
      const angle = index / 20 * Math.PI / 2;
      arcPoints.push(new THREE.Vector3()
        .addScaledVector(firstAxis, Math.cos(angle) * 0.76)
        .addScaledVector(secondAxis, Math.sin(angle) * 0.76));
    }
    const arcCurve = new THREE.CatmullRomCurve3(arcPoints);
    const arc = new THREE.Mesh(
      new THREE.TubeGeometry(arcCurve, 28, 0.032, 8, false),
      rotationMaterial,
    );
    arc.renderOrder = 1001;
    const rotationPicker = new THREE.Mesh(
      new THREE.TubeGeometry(arcCurve, 28, 0.11, 6, false),
      rotationPickerMaterial,
    );
    rotationPicker.userData.handle = rotateHandle;
    rotateHandle.pickers.push(rotationPicker);
    pickers.push(rotationPicker);

    const label = createLabelSprite(AXIS_LABELS[axisName], color);
    label.position.copy(axis).multiplyScalar(1.76);

    group.add(
      shaft,
      tip,
      arrowPicker,
      dashedLine,
      ring,
      scalePicker,
      arc,
      rotationPicker,
      label,
    );
    handles.push(moveHandle, scaleHandle, rotateHandle);
  }

  const center = new THREE.Mesh(
    new THREE.SphereGeometry(0.065, 16, 12),
    new THREE.MeshBasicMaterial({
      color: 0xe9f4f8,
      depthTest: false,
      depthWrite: false,
      toneMapped: false,
    }),
  );
  center.renderOrder = 1002;
  group.add(center);
  scene.add(group);
  return { group, pickers, handles };
}

function handleText(handle) {
  const axis = AXIS_LABELS[handle.axis];
  if (handle.kind === 'move') return `沿 ${axis} 轴移动`;
  if (handle.kind === 'rotate') return `绕 ${axis} 轴旋转`;
  return `沿 ${axis} 轴缩放`;
}

function matrixTranslation(matrix) {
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
  return identityLinear ? [values[12], values[13], values[14]] : null;
}

function matrixOperation(handle, matrix, uniform = false) {
  const translation = matrixTranslation(matrix);
  return {
    kind: handle.kind,
    axis: handle.axis,
    uniform,
    translation,
    matrix,
  };
}

function seatOnXY(matrix, bounds) {
  let minimumZ = Infinity;
  const corner = new THREE.Vector3();
  for (const x of [bounds.min.x, bounds.max.x]) {
    for (const y of [bounds.min.y, bounds.max.y]) {
      for (const z of [bounds.min.z, bounds.max.z]) {
        corner.set(x, y, z).applyMatrix4(matrix);
        minimumZ = Math.min(minimumZ, corner.z);
      }
    }
  }
  if (Number.isFinite(minimumZ) && Math.abs(minimumZ) > 1e-9) {
    matrix.premultiply(new THREE.Matrix4().makeTranslation(0, 0, -minimumZ));
  }
  return matrix;
}

function rotationMatrix(axis, angle, pivot) {
  return new THREE.Matrix4()
    .makeTranslation(pivot.x, pivot.y, pivot.z)
    .multiply(new THREE.Matrix4().makeRotationAxis(AXIS_VECTORS[axis], angle))
    .multiply(new THREE.Matrix4().makeTranslation(-pivot.x, -pivot.y, -pivot.z));
}

function scaleMatrix(axis, value, uniform, pivot) {
  const factors = [1, 1, 1];
  if (uniform) factors.fill(value);
  else factors[AXIS_NAMES.indexOf(axis)] = value;
  return new THREE.Matrix4()
    .makeTranslation(pivot.x, pivot.y, pivot.z)
    .multiply(new THREE.Matrix4().makeScale(...factors))
    .multiply(new THREE.Matrix4().makeTranslation(-pivot.x, -pivot.y, -pivot.z));
}

export function createModelTransformGumball({
  scene,
  camera,
  canvas,
  editorRoot,
  getBounds,
  onPreview,
  onCommit,
  onInteractionChange,
}) {
  const { group, pickers, handles } = createGumball(scene);
  const editor = {
    root: editorRoot,
    label: editorRoot.querySelector('#model-transform-label'),
    input: editorRoot.querySelector('#model-transform-value'),
    unit: editorRoot.querySelector('#model-transform-unit'),
    error: editorRoot.querySelector('#model-transform-error'),
    cancel: editorRoot.querySelector('#model-transform-cancel'),
  };
  const raycaster = new THREE.Raycaster();
  const pointer = new THREE.Vector2();
  const pivot = new THREE.Vector3();
  const projected = new THREE.Vector3();
  const screenOrigin = new THREE.Vector2();
  const screenHandle = new THREE.Vector2();
  const rotationPlane = new THREE.Plane();
  const rotationStart = new THREE.Vector3();
  const rotationCurrent = new THREE.Vector3();
  let enabled = false;
  let busy = false;
  let dragging;
  let editorState;
  let hovered;

  function setRayFromEvent(event) {
    const rect = canvas.getBoundingClientRect();
    pointer.set(
      (event.clientX - rect.left) / rect.width * 2 - 1,
      -(event.clientY - rect.top) / rect.height * 2 + 1,
    );
    raycaster.setFromCamera(pointer, camera);
  }

  function hitHandle(event) {
    if (!enabled || !group.visible) return null;
    setRayFromEvent(event);
    const hit = raycaster.intersectObjects(pickers, false)[0];
    return hit?.object?.userData?.handle ?? null;
  }

  function setHighlight(handle) {
    if (hovered === handle) return;
    if (hovered) {
      for (const material of hovered.materials) {
        material.color.copy(material.userData.baseColor);
      }
    }
    hovered = handle;
    if (hovered) {
      for (const material of hovered.materials) {
        material.userData.baseColor ??= material.color.clone();
        material.color.copy(material.userData.baseColor).lerp(WHITE, 0.45);
      }
    }
    syncCanvasState();
  }

  function syncCanvasState() {
    canvas.dataset.modelGumball = group.visible ? 'visible' : 'hidden';
    canvas.dataset.modelTransform = dragging
      ? `${dragging.handle.kind}-${dragging.handle.axis}`
      : hovered
        ? `${hovered.kind}-${hovered.axis}`
        : '';
  }

  function projectToClient(point, output) {
    const rect = canvas.getBoundingClientRect();
    projected.copy(point).project(camera);
    output.set(
      rect.left + (projected.x * 0.5 + 0.5) * rect.width,
      rect.top + (-projected.y * 0.5 + 0.5) * rect.height,
    );
  }

  function handleScreenVector(worldOffset) {
    const end = pivot.clone().add(worldOffset);
    projectToClient(pivot, screenOrigin);
    projectToClient(end, screenHandle);
    return screenHandle.clone().sub(screenOrigin);
  }

  function dragMatrix(event) {
    const handle = dragging.handle;
    const dx = event.clientX - dragging.startX;
    const dy = event.clientY - dragging.startY;
    if (handle.kind === 'move') {
      const distance = 1.4 * group.scale.x;
      const screen = handleScreenVector(
        AXIS_VECTORS[handle.axis].clone().multiplyScalar(distance),
      );
      const screenLength = Math.max(screen.length(), 14);
      const pixels = (dx * screen.x + dy * screen.y) / screenLength;
      const amount = pixels * distance / screenLength;
      const matrix = new THREE.Matrix4().makeTranslation(
        ...AXIS_VECTORS[handle.axis].clone().multiplyScalar(amount).toArray(),
      );
      return matrixOperation(handle, seatOnXY(matrix, dragging.startBounds));
    }
    if (handle.kind === 'scale') {
      const distance = 1.32 * group.scale.x;
      const screen = handleScreenVector(
        OPPOSITE_AXIS[handle.axis].clone().multiplyScalar(distance),
      );
      const screenLength = Math.max(screen.length(), 24);
      const pixels = (dx * screen.x + dy * screen.y) / screenLength;
      const factor = THREE.MathUtils.clamp(1 + pixels / screenLength, 0.05, 20);
      const uniform = event.shiftKey;
      const matrix = scaleMatrix(
        handle.axis,
        factor,
        uniform,
        dragging.pivot,
      );
      return matrixOperation(
        handle,
        seatOnXY(matrix, dragging.startBounds),
        uniform,
      );
    }
    setRayFromEvent(event);
    const intersection = raycaster.ray.intersectPlane(
      rotationPlane,
      rotationCurrent,
    );
    let angle;
    if (intersection && dragging.rotationStart) {
      const axis = AXIS_VECTORS[handle.axis];
      const current = intersection.clone().sub(dragging.pivot);
      current.addScaledVector(axis, -current.dot(axis));
      const start = dragging.rotationStart.clone();
      start.addScaledVector(axis, -start.dot(axis));
      if (current.lengthSq() > 1e-10 && start.lengthSq() > 1e-10) {
        current.normalize();
        start.normalize();
        angle = Math.atan2(
          axis.dot(start.clone().cross(current)),
          start.dot(current),
        );
      }
    }
    if (!Number.isFinite(angle)) {
      angle = (dx - dy) * 0.009;
    }
    const matrix = rotationMatrix(handle.axis, angle, dragging.pivot);
    return matrixOperation(handle, seatOnXY(matrix, dragging.startBounds));
  }

  function openEditor(handle, uniform, clientX, clientY) {
    editorState = { handle, uniform };
    const isScale = handle.kind === 'scale';
    editor.label.textContent = isScale && uniform
      ? '等比缩放倍数'
      : handleText(handle);
    editor.unit.textContent = handle.kind === 'move'
      ? 'mm'
      : handle.kind === 'rotate'
        ? '°'
        : '倍';
    editor.input.step = handle.kind === 'scale' ? '0.05' : handle.kind === 'rotate' ? '1' : '0.1';
    editor.input.min = handle.kind === 'scale' ? '0.05' : '';
    editor.input.value = handle.kind === 'scale' ? '1' : '0';
    editor.error.textContent = '';
    editor.root.hidden = false;
    const viewport = canvas.parentElement;
    const rect = canvas.getBoundingClientRect();
    const left = THREE.MathUtils.clamp(
      clientX - rect.left + 14,
      8,
      Math.max(8, viewport.clientWidth - 238),
    );
    const top = THREE.MathUtils.clamp(
      clientY - rect.top + 14,
      8,
      Math.max(8, viewport.clientHeight - 172),
    );
    editor.root.style.left = `${left}px`;
    editor.root.style.top = `${top}px`;
    editor.input.focus();
    editor.input.select();
  }

  function closeEditor() {
    editorState = undefined;
    editor.root.hidden = true;
    editor.error.textContent = '';
  }

  function valueMatrix(handle, value, uniform) {
    const bounds = getBounds();
    if (!bounds || bounds.isEmpty()) return null;
    const center = bounds.getCenter(new THREE.Vector3());
    let matrix;
    if (handle.kind === 'move') {
      matrix = new THREE.Matrix4().makeTranslation(
        ...AXIS_VECTORS[handle.axis].clone().multiplyScalar(value).toArray(),
      );
    } else if (handle.kind === 'rotate') {
      matrix = rotationMatrix(
        handle.axis,
        THREE.MathUtils.degToRad(value),
        center,
      );
    } else {
      matrix = scaleMatrix(handle.axis, value, uniform, center);
    }
    return matrixOperation(
      handle,
      seatOnXY(matrix, bounds),
      uniform,
    );
  }

  function endDrag(commit, event = null) {
    if (!dragging) return;
    const active = dragging;
    dragging = undefined;
    try {
      canvas.releasePointerCapture(active.pointerId);
    } catch {}
    onInteractionChange(false);
    const moved = Math.hypot(
      (event?.clientX ?? active.startX) - active.startX,
      (event?.clientY ?? active.startY) - active.startY,
    ) > POINTER_LIMIT_PX;
    if (commit && moved) {
      onCommit(active.matrix ?? dragMatrix(event ?? {
        clientX: active.startX,
        clientY: active.startY,
        shiftKey: active.uniform,
      }));
      return;
    }
    onPreview(IDENTITY, {
      kind: active.handle.kind,
      axis: active.handle.axis,
      uniform: active.uniform,
      translation: [0, 0, 0],
      matrix: IDENTITY,
    });
    if (commit) {
      openEditor(
        active.handle,
        active.uniform,
        active.startX,
        active.startY,
      );
    }
  }

  function handlePointerDown(event) {
    if (event.button !== 0 || busy || !enabled || !group.visible) return;
    if (editorState && !editor.root.contains(event.target)) closeEditor();
    const handle = hitHandle(event);
    if (!handle) return;
    event.preventDefault();
    event.stopImmediatePropagation();
    closeEditor();
    const bounds = getBounds();
    if (!bounds || bounds.isEmpty()) return;
    dragging = {
      handle,
      pointerId: event.pointerId,
      startX: event.clientX,
      startY: event.clientY,
      startBounds: bounds.clone(),
      pivot: bounds.getCenter(new THREE.Vector3()),
      uniform: event.shiftKey,
      matrix: null,
      rotationStart: null,
    };
    if (handle.kind === 'rotate') {
      rotationPlane.setFromNormalAndCoplanarPoint(
        AXIS_VECTORS[handle.axis],
        dragging.pivot,
      );
      setRayFromEvent(event);
      const intersection = raycaster.ray.intersectPlane(
        rotationPlane,
        rotationStart,
      );
      if (intersection) {
        const axis = AXIS_VECTORS[handle.axis];
        const vector = rotationStart.clone().sub(dragging.pivot);
        vector.addScaledVector(axis, -vector.dot(axis));
        dragging.rotationStart = vector;
      }
    }
    try {
      canvas.setPointerCapture(event.pointerId);
    } catch {}
    canvas.style.cursor = 'grabbing';
    onInteractionChange(true);
    syncCanvasState();
  }

  function handlePointerMove(event) {
    if (!dragging) {
      if (event.buttons !== 0) return;
      if (busy || !enabled || !group.visible) return;
      const handle = hitHandle(event);
      setHighlight(handle);
      canvas.style.cursor = handle ? 'pointer' : 'grab';
      return;
    }
    if (event.pointerId !== dragging.pointerId) return;
    event.preventDefault();
    dragging.uniform = dragging.handle.kind === 'scale' && event.shiftKey;
    dragging.matrix = dragMatrix(event);
    onPreview(dragging.matrix.matrix, dragging.matrix);
  }

  function handlePointerUp(event) {
    if (!dragging || event.pointerId !== dragging.pointerId) return;
    event.preventDefault();
    event.stopImmediatePropagation();
    canvas.style.cursor = 'grab';
    endDrag(true, event);
    syncCanvasState();
  }

  function handlePointerCancel(event) {
    if (!dragging || event.pointerId !== dragging.pointerId) return;
    canvas.style.cursor = 'grab';
    endDrag(false);
    syncCanvasState();
  }

  function handleEditorSubmit(event) {
    event.preventDefault();
    if (!editorState) return;
    const value = editor.input.valueAsNumber;
    if (!Number.isFinite(value) || (editorState.handle.kind === 'scale' && value <= 0)) {
      editor.error.textContent = editorState.handle.kind === 'scale'
        ? '缩放倍数须大于 0。'
        : '请输入有效的有限数值。';
      editor.input.focus();
      return;
    }
    const unchanged = editorState.handle.kind === 'scale' ? value === 1 : value === 0;
    if (unchanged) {
      closeEditor();
      return;
    }
    const operation = valueMatrix(
      editorState.handle,
      value,
      editorState.uniform,
    );
    if (!operation) return;
    closeEditor();
    onCommit(operation);
  }

  function handleKeyDown(event) {
    if (event.key !== 'Escape') return;
    if (dragging) {
      event.preventDefault();
      endDrag(false);
      return;
    }
    if (editorState) {
      event.preventDefault();
      closeEditor();
    }
  }

  function handleDocumentPointerDown(event) {
    if (editorState && !editor.root.contains(event.target)) closeEditor();
  }

  function update() {
    if (!group.visible) return;
    const bounds = getBounds();
    if (!bounds || bounds.isEmpty()) {
      hide();
      return;
    }
    bounds.getCenter(group.position);
    const distance = camera.position.distanceTo(group.position);
    const height = Math.max(1, canvas.clientHeight);
    const worldPerPixel = 2 * distance
      * Math.tan(THREE.MathUtils.degToRad(camera.fov * 0.5))
      / height;
    group.scale.setScalar(worldPerPixel * 78);
    group.updateMatrixWorld(true);
  }

  function show() {
    if (!enabled || !getBounds()) return;
    group.visible = true;
    update();
    syncCanvasState();
  }

  function hide() {
    closeEditor();
    if (dragging) endDrag(false);
    group.visible = false;
    setHighlight(null);
    if (enabled) canvas.style.cursor = 'grab';
    syncCanvasState();
  }

  function setEnabled(next) {
    enabled = Boolean(next);
    if (!enabled) hide();
  }

  function setBusy(next) {
    busy = Boolean(next);
  }

  function refresh() {
    if (!group.visible) return;
    update();
  }

  canvas.addEventListener('pointerdown', handlePointerDown, { capture: true });
  window.addEventListener('pointermove', handlePointerMove, { capture: true });
  window.addEventListener('pointerup', handlePointerUp, { capture: true });
  window.addEventListener('pointercancel', handlePointerCancel, { capture: true });
  window.addEventListener('keydown', handleKeyDown);
  document.addEventListener('pointerdown', handleDocumentPointerDown, { capture: true });
  editor.root.addEventListener('submit', handleEditorSubmit);
  editor.cancel.addEventListener('click', closeEditor);

  return {
    group,
    handles,
    update,
    show,
    hide,
    refresh,
    setEnabled,
    setBusy,
    get visible() {
      return group.visible;
    },
    get editing() {
      return Boolean(editorState);
    },
    dispose() {
      canvas.removeEventListener('pointerdown', handlePointerDown, { capture: true });
      window.removeEventListener('pointermove', handlePointerMove, { capture: true });
      window.removeEventListener('pointerup', handlePointerUp, { capture: true });
      window.removeEventListener('pointercancel', handlePointerCancel, { capture: true });
      window.removeEventListener('keydown', handleKeyDown);
      document.removeEventListener('pointerdown', handleDocumentPointerDown, { capture: true });
      editor.root.removeEventListener('submit', handleEditorSubmit);
      editor.cancel.removeEventListener('click', closeEditor);
      scene.remove(group);
    },
  };
}
