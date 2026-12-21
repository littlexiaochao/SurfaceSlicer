import * as THREE from 'three';
import { createRobotPreview } from './robot_preview.js';

const UP = new THREE.Vector3(0, 0, 1);
const MAX_PREVIEW_STEP_MM = 5;
const MAX_PREVIEW_TURN_RAD = THREE.MathUtils.degToRad(6);
const PREVIEW_FRAME_MS = 1000 / 30;

async function readJson(response) {
  const result = await response.json();
  if (!response.ok) throw new Error(result.error || `HTTP ${response.status}`);
  return result;
}

function transform(position, angles) {
  return new THREE.Matrix4().makeRotationFromEuler(new THREE.Euler(...angles, 'ZYX')).setPosition(...position);
}

function matrixRows(matrix) {
  const values = matrix.elements;
  return [0, 1, 2, 3].map((row) => [values[row], values[4 + row], values[8 + row], values[12 + row]]);
}

function jointMotion(geometry, flangeFromTcp) {
  const joints = geometry.kinematic_chain;
  const tool = geometry.tool_transform;
  const linkFromFlange = transform(tool.origin_xyz_m, tool.origin_rpy_rad);
  const frames = joints.map((joint) => transform(joint.origin_xyz_m, joint.origin_rpy_rad));
  const axes = joints.map((joint) => new THREE.Vector3().fromArray(joint.axis).normalize());

  function forward(angles) {
    const matrix = new THREE.Matrix4();
    const rotation = new THREE.Matrix4();
    const links = [matrixRows(matrix)];
    for (const [index, frame] of frames.entries()) {
      rotation.makeRotationAxis(axes[index], THREE.MathUtils.degToRad(angles[index]));
      matrix.multiply(frame).multiply(rotation);
      links.push(matrixRows(matrix));
    }
    matrix.multiply(linkFromFlange);
    return {
      joints_deg: angles,
      link_matrices: links,
      flange_matrix: matrixRows(matrix),
      tcp_matrix: matrixRows(matrix.multiply(flangeFromTcp)),
    };
  }

  function framesBetween(start, end, speedPct) {
    const initial = start.joints_deg;
    const deltas = end.joints_deg.map((angle, index) => angle - initial[index]);
    // The peak slope of smoothstep's quintic is 1.875 at the midpoint.
    const seconds = 1.875 * Math.max(...deltas.map((angle, index) => (
      Math.abs(angle) / (joints[index].max_velocity_deg_s * speedPct / 100)
    )));
    const count = Math.max(1, Math.ceil(1000 * seconds / PREVIEW_FRAME_MS));
    return Array.from({ length: count }, (_, index) => {
      const t = (index + 1) / count;
      const fraction = t ** 3 * (10 + t * (-15 + 6 * t));
      const pose = t === 1 ? end : forward(initial.map((angle, i) => angle + deltas[i] * fraction));
      return { durationMs: 1000 * seconds / count, solution: { reachable: true, pose } };
    });
  }
  return { framesBetween, forward };
}

export async function createRobotSimulation({ environmentMap = null } = {}) {
  const preview = createRobotPreview({ environmentMap });
  const [model, geometry] = await Promise.all([
    fetch('/api/robot/model').then(readJson),
    preview.load(),
  ]);
  const [x, y, z, a, b, c] = model.platform_xyzabc_mm_deg;
  const [tx, ty, tz, ta, tb, tc] = model.tool_xyzabc_mm_deg;
  const radians = THREE.MathUtils.degToRad;
  const platformFromRobot = transform([x, y, z], [c, b, a].map(radians)).invert();
  const flangeFromTcp = transform([tx / 1000, ty / 1000, tz / 1000], [tc, tb, ta].map(radians));
  const cadFromRobot = new THREE.Matrix4();
  const homePose = model.demo_pose;
  const { framesBetween, forward } = jointMotion(geometry, flangeFromTcp);
  preview.setPose(homePose);

  function solve(targets, origin, seed, signal, tcpZWorldWeight = 0) {
    return fetch('/api/robot/poses', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({
        commands: targets,
        platform_origin_mm: origin,
        seed_deg: seed,
        tcp_z_world_weight: tcpZWorldWeight,
      }),
      signal,
    }).then(readJson);
  }

  async function boundaryFrames(command, { origin, approachHeightMm = 10, approachSpeedPct = 10,
    travelSpeedMmS = 100, returning = false, seed, signal, tcpZWorldWeight = 0 }) {
    const count = Math.max(1, Math.ceil(approachHeightMm / MAX_PREVIEW_STEP_MM));
    const durationMs = 1000 * approachHeightMm / (Math.min(travelSpeedMmS, 100) * count);
    const target = commandTarget(command);
    let currentSeed = returning ? seed : homePose.joints_deg;
    const linear = [];
    for (let from = 0; from <= count; from += model.max_commands) {
      const size = Math.min(model.max_commands, count + 1 - from);
      const targets = Array.from({ length: size }, (_, offset) => {
        const step = from + offset;
        const lift = approachHeightMm * (returning ? step : count - step) / count;
        return { ...target, position_mm: [command.x, command.y, command.z + lift] };
      });
      const batch = await solve(targets, origin, currentSeed, signal, tcpZWorldWeight);
      for (const solution of batch.poses) {
        if (!solution.reachable) throw new Error(solution.error || '机械臂无法到达进出场路径。');
        linear.push({ durationMs: linear.length ? durationMs : 0, solution });
      }
      currentSeed = batch.seed_deg;
    }
    if (returning) return [...linear, ...framesBetween(linear.at(-1).solution.pose, homePose, approachSpeedPct)];
    return [{ durationMs: 0, solution: { reachable: true, pose: homePose } },
      ...framesBetween(homePose, linear[0].solution.pose, approachSpeedPct), ...linear.slice(1)];
  }

  return {
    group: preview.group,
    homePose,
    bounds: (target) => preview.bounds(target),
    setPose: (pose, violations = pose?.joint_limit_violations ?? []) => preview.setPose(pose, violations),
    setJointLimitViolations: (violations) => preview.setJointLimitViolations(violations),
    poseFromJoints: (jointsDeg) => forward(jointsDeg),
    setPlatformOrigin(origin) {
      cadFromRobot.makeTranslation(...origin).multiply(platformFromRobot);
      preview.setBaseFrame(cadFromRobot);
    },
    solve,
    boundaryFrames,
  };
}

export function commandTarget(command) {
  return { position_mm: [command.x, command.y, command.z], normal: command.normal };
}

function unitNormal(command) {
  const normal = command.normal ? new THREE.Vector3().fromArray(command.normal) : UP.clone();
  return normal.lengthSq() > 0 ? normal.normalize() : UP.clone();
}

export function* robotFrames(commandAtStep, fromStep, lastStep, speedOverride = null) {
  let previousPosition;
  let previousNormal;
  for (let step = fromStep; step <= lastStep; step += 1) {
    const command = commandAtStep(step);
    const position = new THREE.Vector3(command.x, command.y, command.z);
    const normal = unitNormal(command);
    const distance = previousPosition?.distanceTo(position) ?? 0;
    const turn = previousNormal?.angleTo(normal) ?? 0;
    const count = Math.max(1, Math.ceil(distance / MAX_PREVIEW_STEP_MM), Math.ceil(turn / MAX_PREVIEW_TURN_RAD));
    const targetRotation = new THREE.Quaternion().setFromUnitVectors(previousNormal ?? normal, normal);
    const speed = Number.isFinite(speedOverride) && speedOverride > 0
      ? speedOverride : command.speed > 0 ? command.speed : 30;
    const time = command.role === 'prime' || command.role === 'retract'
      ? Math.abs(command.extrusion ?? 0) / 30 : distance / speed;
    for (let index = 1; index <= count; index += 1) {
      const fraction = index / count;
      const point = previousPosition?.clone().lerp(position, fraction) ?? position;
      const axis = previousNormal?.clone().applyQuaternion(new THREE.Quaternion().slerp(targetRotation, fraction)) ?? normal;
      yield {
        step: index === count ? step : null,
        durationMs: Math.min(150, 1000 * time / count),
        target: { position_mm: point.toArray(), normal: axis.toArray() },
      };
    }
    previousPosition = position;
    previousNormal = normal;
  }
}
