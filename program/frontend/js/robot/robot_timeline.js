export const JOB_PROGRESS_MAX = 1000;

const APPROACH_END = 49;
const CALIBRATION_START = 50;
const CALIBRATION_END = 109;
const PRINT_END = 949;
const RETURN_START = PRINT_END + 1;

function clamp(value, lower, upper) {
  return Math.min(upper, Math.max(lower, value));
}

export function createRobotTimeline(payload) {
  let totalSteps = 0;
  const layers = [];
  for (const { layer, step_count: stepCount } of payload.layers) {
    if (stepCount <= 0) continue;
    layers.push({ layer, stepCount, offset: totalSteps });
    totalSteps += stepCount;
  }
  const first = layers[0];
  const last = layers[layers.length - 1];
  const calibrationLayer = payload.layers.find(({ layer }) => layer === first?.layer);
  const calibrationSteps = clamp(calibrationLayer?.calibration_steps ?? 0, 0, first?.stepCount ?? 0);
  const printSteps = totalSteps - calibrationSteps;
  const printStart = calibrationSteps ? CALIBRATION_END + 1 : CALIBRATION_START;
  const ranges = {
    entry: [0, APPROACH_END],
    calibration: calibrationSteps ? [CALIBRATION_START, CALIBRATION_END] : [printStart, printStart],
    print: [printStart, PRINT_END],
    return: [RETURN_START, JOB_PROGRESS_MAX],
  };

  function phaseStart(phase) {
    return ranges[phase][0];
  }

  function phaseProgress(phase, fraction) {
    const [start, end] = ranges[phase];
    return Math.round(start + clamp(fraction, 0, 1) * (end - start));
  }

  function locate(globalStep) {
    let lower = 0;
    let upper = layers.length - 1;
    while (lower < upper) {
      const middle = Math.floor((lower + upper + 1) / 2);
      if (layers[middle].offset <= globalStep) lower = middle;
      else upper = middle - 1;
    }
    const layer = layers[lower];
    return { layer, step: globalStep - layer.offset };
  }

  function at(value) {
    const position = clamp(Math.round(value), 0, JOB_PROGRESS_MAX);
    if (position <= APPROACH_END) return { phase: 'entry', progress: position / APPROACH_END };
    if (position >= RETURN_START) {
      return { phase: 'return', progress: (position - RETURN_START) / (JOB_PROGRESS_MAX - RETURN_START) };
    }
    if (calibrationSteps && position <= CALIBRATION_END) {
      const progress = (position - CALIBRATION_START) / (CALIBRATION_END - CALIBRATION_START);
      return { phase: 'calibration', progress, ...locate(Math.round(progress * (calibrationSteps - 1))) };
    }
    if (!printSteps) return { phase: 'return', progress: 0 };
    const progress = (position - printStart) / (PRINT_END - printStart);
    return { phase: 'print', progress, ...locate(calibrationSteps + Math.round(progress * (printSteps - 1))) };
  }

  function progressAt(layer, localStep) {
    const globalStep = layer.offset + clamp(Math.round(localStep), 0, layer.stepCount - 1);
    return globalStep < calibrationSteps
      ? phaseProgress('calibration', globalStep / Math.max(1, calibrationSteps - 1))
      : phaseProgress('print', (globalStep - calibrationSteps) / Math.max(1, printSteps - 1));
  }

  return { layers, first, last, totalSteps, calibrationSteps, at, progressAt, phaseStart, phaseProgress };
}
