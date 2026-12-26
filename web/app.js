import createFocWasm from "./foc_wasm.js";

const FIELD = Object.freeze({
  time: 0,
  speed: 1,
  speedReference: 2,
  theta: 3,
  thetaHat: 4,
  id: 5,
  iq: 6,
  ia: 7,
  ib: 8,
  ic: 9,
  vd: 10,
  vq: 11,
  torque: 12,
  load: 13,
  smoEnabled: 14,
});
const BUFFER_SIZE = 2048;
const CONTROL_DT = 50.0e-6;
const PLANT_DT = 10.0e-6;
const PLANT_SUBSTEPS = 5;
const MAX_FRAME_SECONDS = 0.1;
const MAX_TICKS_PER_FRAME = 5000;
const RAD_S_TO_RPM = 60.0 / (2.0 * Math.PI);
const RPM_TO_RAD_S = (2.0 * Math.PI) / 60.0;
const LOAD_PULSE_NM = 0.3;
const LOAD_PULSE_SECONDS = 0.25;
const TAU = 2.0 * Math.PI;

const ui = Object.freeze({
  status: document.querySelector("#run-status"),
  speedReference: document.querySelector("#speed-reference"),
  speedValue: document.querySelector("#speed-value"),
  loadTorque: document.querySelector("#load-torque"),
  loadValue: document.querySelector("#load-value"),
  currentKp: document.querySelector("#current-kp"),
  currentKpValue: document.querySelector("#current-kp-value"),
  currentKi: document.querySelector("#current-ki"),
  currentKiValue: document.querySelector("#current-ki-value"),
  velocityKp: document.querySelector("#velocity-kp"),
  velocityKpValue: document.querySelector("#velocity-kp-value"),
  velocityKi: document.querySelector("#velocity-ki"),
  velocityKiValue: document.querySelector("#velocity-ki-value"),
  sensorless: document.querySelector("#feedback-mode"),
  feedbackLabel: document.querySelector("#feedback-label"),
  simSpeed: document.querySelector("#sim-speed"),
  play: document.querySelector("#play-button"),
  step: document.querySelector("#step-button"),
  reset: document.querySelector("#reset-button"),
  pulse: document.querySelector("#inject-pulse"),
  currentSpeed: document.querySelector("#current-speed"),
  currentTorque: document.querySelector("#current-torque"),
  simTime: document.querySelector("#sim-time"),
  currentId: document.querySelector("#current-id"),
  currentIq: document.querySelector("#current-iq"),
  phaseMode: document.querySelector("#phase-plot-mode"),
  phasePlotTitle: document.querySelector("#phase-plot-title"),
  phaseLegend: document.querySelector("#phase-legend"),
  rotorCanvas: document.querySelector("#rotor-canvas"),
  speedCanvas: document.querySelector("#speed-plot"),
  dqCanvas: document.querySelector("#dq-plot"),
  phaseCanvas: document.querySelector("#phase-plot"),
});

const ring = Object.freeze({
  time: new Float32Array(BUFFER_SIZE),
  speed: new Float32Array(BUFFER_SIZE),
  speedReference: new Float32Array(BUFFER_SIZE),
  id: new Float32Array(BUFFER_SIZE),
  iq: new Float32Array(BUFFER_SIZE),
  ia: new Float32Array(BUFFER_SIZE),
  ib: new Float32Array(BUFFER_SIZE),
  ic: new Float32Array(BUFFER_SIZE),
  theta: new Float32Array(BUFFER_SIZE),
  thetaHat: new Float32Array(BUFFER_SIZE),
  torque: new Float32Array(BUFFER_SIZE),
});

const COLORS = Object.freeze({
  mint: "#71e3bd",
  blue: "#65b9f5",
  orange: "#f1a969",
  pink: "#e784a5",
  lime: "#bfd87b",
  reference: "#82969a",
  grid: "#293a3f",
  text: "#75898d",
  rotor: "#dbe7e6",
  canvasBg: "#151f23",
});

const SPEED_TRACES = Object.freeze([
  { data: ring.speed, scale: RAD_S_TO_RPM, min: 0, max: 1250, color: COLORS.mint },
  { data: ring.speedReference, scale: RAD_S_TO_RPM, min: 0, max: 1250, color: COLORS.reference, dash: [5, 4] },
]);
const DQ_TRACES = Object.freeze([
  { data: ring.id, scale: 1, min: -15, max: 15, color: COLORS.blue },
  { data: ring.iq, scale: 1, min: -15, max: 15, color: COLORS.orange },
  { data: ring.torque, scale: 1, min: -1, max: 1, color: COLORS.pink },
]);
const PHASE_TRACES = Object.freeze([
  { data: ring.ia, scale: 1, min: -20, max: 20, color: COLORS.blue },
  { data: ring.ib, scale: 1, min: -20, max: 20, color: COLORS.orange },
  { data: ring.ic, scale: 1, min: -20, max: 20, color: COLORS.pink },
]);
const ANGLE_TRACES = Object.freeze([
  { data: ring.theta, scale: 1, min: 0, max: TAU, color: COLORS.blue },
  { data: ring.thetaHat, scale: 1, min: 0, max: TAU, color: COLORS.orange, dash: [4, 3] },
]);

function formatInteger(value) { return `${Math.round(value)}`; }
function formatDecimal(value) { return value.toFixed(1); }
function formatElectricalAngle(value) { return `${(value / Math.PI).toFixed(1)}π`; }
const SPEED_PLOT_OPTIONS = Object.freeze({ min: 0, max: 1250, span: 0.08, format: formatInteger });
const DQ_PLOT_OPTIONS = Object.freeze({
  min: -15,
  max: 15,
  span: 0.08,
  format: formatInteger,
  rightAxis: Object.freeze({ min: -1, max: 1, format: formatDecimal }),
});
const PHASE_PLOT_OPTIONS = Object.freeze({ min: -20, max: 20, span: 0.08, format: formatInteger });
const ANGLE_PLOT_OPTIONS = Object.freeze({ min: 0, max: TAU, span: 0.08, format: formatElectricalAngle });

let wasmModule = null;
let simulator = 0;
let telemetry = null;
let ringHead = 0;
let ringCount = 0;
let playing = false;
let accumulator = 0.0;
let previousFrameTime = null;
let pulseEndTime = null;
let pulseActive = false;

function setStatus(text, state = "") {
  ui.status.className = `status-chip ${state}`.trim();
  ui.status.lastChild.textContent = ` ${text}`;
}

function setEnabled(enabled) {
  for (const control of [ui.play, ui.step, ui.reset, ui.pulse]) {
    control.disabled = !enabled;
  }
}

function speedReferenceRadPerSecond() {
  return Number(ui.speedReference.value) * RPM_TO_RAD_S;
}

function nominalLoadTorque() {
  return Number(ui.loadTorque.value);
}

function applyGains() {
  if (simulator === 0) return;
  wasmModule._foc_wasm_set_pi_gains(
    simulator,
    Number(ui.currentKp.value),
    Number(ui.currentKi.value),
    Number(ui.velocityKp.value),
    Number(ui.velocityKi.value),
  );
}

function applySpeedReference() {
  if (simulator !== 0) {
    wasmModule._foc_wasm_set_speed_ref(simulator, speedReferenceRadPerSecond());
  }
}

function applyLoadTorque() {
  if (simulator !== 0) {
    wasmModule._foc_wasm_set_load_torque(
      simulator,
      nominalLoadTorque() + (pulseActive ? LOAD_PULSE_NM : 0.0),
    );
  }
}

function updateSliderReadouts() {
  ui.speedValue.value = `${Number(ui.speedReference.value).toFixed(0)} RPM`;
  ui.loadValue.value = `${Number(ui.loadTorque.value).toFixed(2)} N·m`;
  ui.currentKpValue.value = Number(ui.currentKp.value).toFixed(2);
  ui.currentKiValue.value = Number(ui.currentKi.value).toFixed(0);
  ui.velocityKpValue.value = Number(ui.velocityKp.value).toFixed(3);
  ui.velocityKiValue.value = Number(ui.velocityKi.value).toFixed(2);
}

function clearRing() {
  for (const key of Object.keys(ring)) ring[key].fill(0.0);
  ringHead = 0;
  ringCount = 0;
}

function captureTelemetry() {
  const index = ringHead;
  ring.time[index] = telemetry[FIELD.time];
  ring.speed[index] = telemetry[FIELD.speed];
  ring.speedReference[index] = telemetry[FIELD.speedReference];
  ring.id[index] = telemetry[FIELD.id];
  ring.iq[index] = telemetry[FIELD.iq];
  ring.ia[index] = telemetry[FIELD.ia];
  ring.ib[index] = telemetry[FIELD.ib];
  ring.ic[index] = telemetry[FIELD.ic];
  ring.theta[index] = telemetry[FIELD.theta];
  ring.thetaHat[index] = telemetry[FIELD.thetaHat];
  ring.torque[index] = telemetry[FIELD.torque];
  ringHead = (ringHead + 1) % BUFFER_SIZE;
  if (ringCount < BUFFER_SIZE) ++ringCount;
}

function setPlaying(next) {
  playing = next;
  ui.play.innerHTML = playing ? '<span aria-hidden="true">Ⅱ</span> Pause' : '<span aria-hidden="true">▶</span> Play';
  setStatus(playing ? "Running" : "Paused", playing ? "running" : "ready");
  if (playing) previousFrameTime = null;
}

function resetSimulation() {
  if (simulator === 0) return;
  setPlaying(false);
  wasmModule._foc_wasm_reset(simulator);
  clearRing();
  accumulator = 0.0;
  pulseActive = false;
  pulseEndTime = null;
  ui.pulse.classList.remove("active");
  applyGains();
  applyLoadTorque();
  wasmModule._foc_wasm_set_sensorless_mode(simulator, ui.sensorless.checked);
  applySpeedReference();
  captureTelemetry();
  updateReadouts();
}

function updateReadouts() {
  if (telemetry === null) return;
  const rpm = telemetry[FIELD.speed] * RAD_S_TO_RPM;
  ui.currentSpeed.textContent = rpm.toFixed(1);
  ui.currentTorque.textContent = telemetry[FIELD.torque].toFixed(3);
  ui.simTime.textContent = telemetry[FIELD.time].toFixed(3);
  ui.currentId.textContent = telemetry[FIELD.id].toFixed(2);
  ui.currentIq.textContent = telemetry[FIELD.iq].toFixed(2);
  ui.feedbackLabel.textContent = ui.sensorless.checked ? "SMO observer" : "Encoder";
  ui.pulse.classList.toggle("active", pulseActive);
}

function advanceOneTick() {
  wasmModule._foc_wasm_step_batch(simulator, PLANT_SUBSTEPS, PLANT_DT);
  captureTelemetry();
  if (pulseEndTime !== null && telemetry[FIELD.time] >= pulseEndTime) {
    pulseActive = false;
    pulseEndTime = null;
    applyLoadTorque();
  }
}

function resizeCanvas(canvas) {
  const rect = canvas.getBoundingClientRect();
  const ratio = Math.max(1.0, window.devicePixelRatio || 1.0);
  const width = Math.max(1, Math.round(rect.width * ratio));
  const height = Math.max(1, Math.round(rect.height * ratio));
  if (canvas.width !== width || canvas.height !== height) {
    canvas.width = width;
    canvas.height = height;
  }
  const context = canvas.getContext("2d");
  context.setTransform(ratio, 0, 0, ratio, 0, 0);
  return { context, width: rect.width, height: rect.height };
}

function orderedRingIndex(offset) {
  return (ringHead - ringCount + offset + BUFFER_SIZE) % BUFFER_SIZE;
}

function drawPlot(canvas, traces, options) {
  const { context, width, height } = resizeCanvas(canvas);
  const left = 39;
  const right = width - (options.rightAxis ? 35 : 8);
  const top = 8;
  const bottom = height - 20;
  const plotWidth = Math.max(1, right - left);
  const plotHeight = Math.max(1, bottom - top);
  const newest = ringCount > 0 ? ring.time[(ringHead - 1 + BUFFER_SIZE) % BUFFER_SIZE] : 0.0;
  const oldestVisible = newest - options.span;

  context.clearRect(0, 0, width, height);
  context.fillStyle = COLORS.canvasBg;
  context.fillRect(left, top, plotWidth, plotHeight);
  context.font = "9px 'DM Mono', monospace";
  context.textAlign = "right";
  context.textBaseline = "middle";

  for (let line = 0; line <= 4; ++line) {
    const fraction = line / 4;
    const y = top + fraction * plotHeight;
    context.strokeStyle = COLORS.grid;
    context.lineWidth = 1;
    context.beginPath();
    context.moveTo(left, y);
    context.lineTo(right, y);
    context.stroke();
    const value = options.max - fraction * (options.max - options.min);
    context.fillStyle = COLORS.text;
    context.fillText(options.format(value), left - 6, y);
  }
  for (let line = 0; line <= 4; ++line) {
    const x = left + (line / 4) * plotWidth;
    context.strokeStyle = COLORS.grid;
    context.beginPath();
    context.moveTo(x, top);
    context.lineTo(x, bottom);
    context.stroke();
  }
  if (options.rightAxis) {
    context.textAlign = "left";
    for (let line = 0; line <= 4; ++line) {
      const fraction = line / 4;
      const y = top + fraction * plotHeight;
      const value = options.rightAxis.max - fraction * (options.rightAxis.max - options.rightAxis.min);
      context.fillStyle = COLORS.text;
      context.fillText(options.rightAxis.format(value), right + 6, y);
    }
  }
  context.fillStyle = COLORS.text;
  context.textAlign = "left";
  context.textBaseline = "bottom";
  context.fillText(`${options.span * 1000} ms`, left, height - 2);
  context.textAlign = "right";
  context.fillText("now", right, height - 2);

  for (const trace of traces) {
    context.strokeStyle = trace.color;
    context.lineWidth = trace.width || 1.55;
    context.setLineDash(trace.dash || []);
    context.beginPath();
    let started = false;
    for (let offset = 0; offset < ringCount; ++offset) {
      const index = orderedRingIndex(offset);
      const time = ring.time[index];
      if (time < oldestVisible) continue;
      const x = right - ((newest - time) / options.span) * plotWidth;
      const value = trace.data[index] * trace.scale;
      const y = bottom - ((value - trace.min) / (trace.max - trace.min)) * plotHeight;
      if (y < top - 2 || y > bottom + 2) continue;
      if (!started) {
        context.moveTo(x, y);
        started = true;
      } else {
        context.lineTo(x, y);
      }
    }
    context.stroke();
    context.setLineDash([]);
  }
}

function drawRotorArrow(context, cx, cy, length, angle, color, dashed = false, lineWidth = 2) {
  const tipX = cx + Math.cos(angle) * length;
  const tipY = cy - Math.sin(angle) * length;
  context.strokeStyle = color;
  context.fillStyle = color;
  context.lineWidth = lineWidth;
  context.setLineDash(dashed ? [5, 4] : []);
  context.beginPath();
  context.moveTo(cx, cy);
  context.lineTo(tipX, tipY);
  context.stroke();
  context.setLineDash([]);
  const head = 7;
  const direction = Math.atan2(tipY - cy, tipX - cx);
  context.beginPath();
  context.moveTo(tipX, tipY);
  context.lineTo(tipX - head * Math.cos(direction - 0.48), tipY - head * Math.sin(direction - 0.48));
  context.lineTo(tipX - head * Math.cos(direction + 0.48), tipY - head * Math.sin(direction + 0.48));
  context.closePath();
  context.fill();
}

function drawRotor() {
  const { context, width, height } = resizeCanvas(ui.rotorCanvas);
  context.clearRect(0, 0, width, height);
  const cx = width * 0.5;
  const cy = height * 0.53;
  const radius = Math.min(height * 0.38, width * 0.17);
  const theta = telemetry[FIELD.theta];
  const thetaHat = telemetry[FIELD.thetaHat];
  const id = telemetry[FIELD.id];
  const iq = telemetry[FIELD.iq];
  const controlAngle = telemetry[FIELD.smoEnabled] > 0.5 ? thetaHat : theta;
  const iAlpha = id * Math.cos(controlAngle) - iq * Math.sin(controlAngle);
  const iBeta = id * Math.sin(controlAngle) + iq * Math.cos(controlAngle);
  const currentAngle = Math.atan2(iBeta, iAlpha);
  const currentLength = Math.min(0.9, Math.hypot(iAlpha, iBeta) / 15.0) * radius;

  context.fillStyle = COLORS.canvasBg;
  context.fillRect(0, 0, width, height);
  context.strokeStyle = "#314248";
  context.lineWidth = 1;
  context.beginPath();
  context.arc(cx, cy, radius, 0, TAU);
  context.stroke();
  context.strokeStyle = "#24343a";
  context.beginPath();
  context.arc(cx, cy, radius * 0.68, 0, TAU);
  context.stroke();

  for (let phase = 0; phase < 6; ++phase) {
    const angle = (phase * TAU) / 6;
    const x1 = cx + Math.cos(angle) * radius * 0.73;
    const y1 = cy - Math.sin(angle) * radius * 0.73;
    const x2 = cx + Math.cos(angle) * radius * 1.06;
    const y2 = cy - Math.sin(angle) * radius * 1.06;
    context.strokeStyle = "#465b60";
    context.lineWidth = 3;
    context.lineCap = "round";
    context.beginPath();
    context.moveTo(x1, y1);
    context.lineTo(x2, y2);
    context.stroke();
  }

  context.strokeStyle = "#33464c";
  context.lineWidth = 1;
  context.beginPath();
  context.moveTo(cx - radius * 1.18, cy);
  context.lineTo(cx + radius * 1.18, cy);
  context.moveTo(cx, cy - radius * 1.18);
  context.lineTo(cx, cy + radius * 1.18);
  context.stroke();

  context.fillStyle = "#20343a";
  context.strokeStyle = "#587078";
  context.lineWidth = 1.5;
  context.beginPath();
  context.arc(cx, cy, radius * 0.46, 0, TAU);
  context.fill();
  context.stroke();
  drawRotorArrow(context, cx, cy, radius * 0.8, theta, COLORS.mint, false, 2.3);
  drawRotorArrow(context, cx, cy, radius * 0.67, thetaHat, COLORS.orange, true, 1.7);
  drawRotorArrow(context, cx, cy, currentLength, currentAngle, COLORS.blue, false, 2.5);
  context.fillStyle = "#dce9e7";
  context.beginPath();
  context.arc(cx, cy, 2.5, 0, TAU);
  context.fill();

  context.font = "10px 'DM Mono', monospace";
  context.fillStyle = COLORS.mint;
  context.fillText("θe", cx + Math.cos(theta) * radius * 0.86 + 5, cy - Math.sin(theta) * radius * 0.86 - 5);
  context.fillStyle = COLORS.orange;
  context.fillText("θ̂e", cx + Math.cos(thetaHat) * radius * 0.72 + 4, cy - Math.sin(thetaHat) * radius * 0.72 + 12);
  context.fillStyle = COLORS.blue;
  context.fillText("iαβ", cx + Math.cos(currentAngle) * (currentLength + 10), cy - Math.sin(currentAngle) * (currentLength + 10));

  const stateX = Math.max(28, width * 0.73);
  const stateY = cy - 28;
  context.fillStyle = "#73888d";
  context.font = "9px 'DM Mono', monospace";
  context.fillText("ROTOR ANGLE", stateX, stateY);
  context.fillStyle = "#cbd8d8";
  context.font = "12px 'DM Mono', monospace";
  context.fillText(`${(theta * 180.0 / Math.PI).toFixed(1)}°`, stateX, stateY + 19);
  context.fillStyle = "#73888d";
  context.font = "9px 'DM Mono', monospace";
  context.fillText("DQ CURRENT", stateX, stateY + 53);
  context.fillStyle = "#cbd8d8";
  context.font = "11px 'DM Mono', monospace";
  context.fillText(`d ${id.toFixed(2)} A`, stateX, stateY + 72);
  context.fillText(`q ${iq.toFixed(2)} A`, stateX, stateY + 89);
}

function updatePhasePlotMode() {
  if (ui.phaseMode.value === "angle") {
    ui.phasePlotTitle.textContent = "Electrical angle tracking";
    ui.phaseLegend.innerHTML = '<span><i class="legend-dot phase-a"></i> θ<sub>e</sub></span><span><i class="legend-dot phase-b"></i> θ̂<sub>e</sub></span>';
  } else {
    ui.phasePlotTitle.textContent = "Three-phase currents";
    ui.phaseLegend.innerHTML = '<span><i class="legend-dot phase-a"></i> i<sub>a</sub></span><span><i class="legend-dot phase-b"></i> i<sub>b</sub></span><span><i class="legend-dot phase-c"></i> i<sub>c</sub></span>';
  }
}

function drawAll() {
  if (telemetry === null) return;
  drawPlot(ui.speedCanvas, SPEED_TRACES, SPEED_PLOT_OPTIONS);
  drawPlot(ui.dqCanvas, DQ_TRACES, DQ_PLOT_OPTIONS);

  if (ui.phaseMode.value === "angle") {
    drawPlot(ui.phaseCanvas, ANGLE_TRACES, ANGLE_PLOT_OPTIONS);
  } else {
    drawPlot(ui.phaseCanvas, PHASE_TRACES, PHASE_PLOT_OPTIONS);
  }
  drawRotor();
  updateReadouts();
}

function injectLoadPulse() {
  if (simulator === 0) return;
  pulseActive = true;
  pulseEndTime = telemetry[FIELD.time] + LOAD_PULSE_SECONDS;
  applyLoadTorque();
  updateReadouts();
}

function simulationFrame(timestampMs) {
  requestAnimationFrame(simulationFrame);
  if (telemetry === null) return;

  if (playing) {
    if (previousFrameTime === null) previousFrameTime = timestampMs;
    const elapsed = Math.min((timestampMs - previousFrameTime) / 1000.0, MAX_FRAME_SECONDS);
    previousFrameTime = timestampMs;
    accumulator += elapsed * Number(ui.simSpeed.value);
    let ticks = Math.min(Math.floor(accumulator / CONTROL_DT), MAX_TICKS_PER_FRAME);
    while (ticks > 0) {
      advanceOneTick();
      accumulator -= CONTROL_DT;
      --ticks;
    }
  } else {
    previousFrameTime = timestampMs;
  }
  drawAll();
}

function bindControls() {
  ui.speedReference.addEventListener("input", () => {
    updateSliderReadouts();
    applySpeedReference();
  });
  ui.loadTorque.addEventListener("input", () => {
    updateSliderReadouts();
    if (!pulseActive) applyLoadTorque();
  });
  for (const gainInput of [ui.currentKp, ui.currentKi, ui.velocityKp, ui.velocityKi]) {
    gainInput.addEventListener("input", () => {
      updateSliderReadouts();
      applyGains();
    });
  }
  ui.sensorless.addEventListener("change", () => {
    if (simulator !== 0) {
      wasmModule._foc_wasm_set_sensorless_mode(simulator, ui.sensorless.checked);
    }
    updateReadouts();
  });
  ui.play.addEventListener("click", () => setPlaying(!playing));
  ui.step.addEventListener("click", () => {
    if (simulator === 0) return;
    advanceOneTick();
    drawAll();
  });
  ui.reset.addEventListener("click", resetSimulation);
  ui.pulse.addEventListener("click", injectLoadPulse);
  ui.phaseMode.addEventListener("change", () => { updatePhasePlotMode(); drawAll(); });
  window.addEventListener("resize", drawAll, { passive: true });
}

async function initialize() {
  bindControls();
  updateSliderReadouts();
  setEnabled(false);
  try {
    wasmModule = await createFocWasm();
    simulator = wasmModule._foc_wasm_create();
    const telemetrySize = wasmModule._foc_wasm_telemetry_size();
    if (telemetrySize !== 15) throw new Error(`Expected 15 telemetry values, got ${telemetrySize}`);
    const pointer = wasmModule._foc_wasm_telemetry_ptr(simulator);
    telemetry = new Float64Array(wasmModule.HEAPF64.buffer, pointer, telemetrySize);
    setEnabled(true);
    updatePhasePlotMode();
    resetSimulation();
    setStatus("Paused", "ready");
    requestAnimationFrame(simulationFrame);
  } catch (error) {
    setStatus("WASM failed to load", "error");
    console.error("Could not initialize the FOC simulator", error);
  }
}

initialize();
