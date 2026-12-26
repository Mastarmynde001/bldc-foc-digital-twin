import { readFile } from "node:fs/promises";
import { fileURLToPath } from "node:url";
import path from "node:path";

const root = path.resolve(path.dirname(fileURLToPath(import.meta.url)), "..");
const wasmBytes = await readFile(path.join(root, "web", "foc_wasm.wasm"));
const wasmBinary = wasmBytes.buffer.slice(
  wasmBytes.byteOffset,
  wasmBytes.byteOffset + wasmBytes.byteLength,
);
const factory = (await import(path.join(root, "web", "foc_wasm.js"))).default;
const instantiateWasm = (imports, receive) => {
  WebAssembly.instantiate(wasmBinary, imports).then(({ instance, module }) => {
    receive(instance, module);
  });
  return {};
};
const wasm = await factory({ instantiateWasm });
const simulator = wasm._foc_wasm_create();
const plantDt = 1.0e-5;
const batchSubsteps = 5;
const batchSeconds = plantDt * batchSubsteps;
const telemetryCount = wasm._foc_wasm_telemetry_size();
const telemetryPointer = wasm._foc_wasm_telemetry_ptr(simulator);
const telemetry = new Float64Array(
  wasm.HEAPF64.buffer,
  telemetryPointer,
  telemetryCount,
);
const field = Object.freeze({
  time: 0,
  speed: 1,
  speedReference: 2,
  theta: 3,
  thetaHat: 4,
  id: 5,
  iq: 6,
  torque: 12,
  load: 13,
  smoEnabled: 14,
});
const samples = [];
let finiteSampleCount = 0;

function advance(seconds) {
  const batches = Math.round(seconds / batchSeconds);
  for (let batch = 0; batch < batches; ++batch) {
    const advanced = wasm._foc_wasm_step_batch(
      simulator,
      batchSubsteps,
      plantDt,
    );
    if (advanced !== batchSubsteps) {
      throw new Error(`step_batch returned ${advanced}, expected ${batchSubsteps}`);
    }
    const values = Array.from(telemetry);
    const finite = values.every(Number.isFinite);
    if (finite) ++finiteSampleCount;
    samples.push({ values, finite });
  }
}

function samplesBetween(start, end) {
  return samples.filter(
    ({ values }) => values[field.time] >= start && values[field.time] < end,
  );
}

function mean(items, index) {
  return items.reduce((sum, item) => sum + item.values[index], 0.0) / items.length;
}

function wrappedAngleDifference(angleA, angleB) {
  const difference = angleA - angleB;
  return Math.atan2(Math.sin(difference), Math.cos(difference));
}

const results = [];
function record(name, passed, metrics) {
  results.push({ name, passed, metrics });
}

try {
  wasm._foc_wasm_reset(simulator);
  wasm._foc_wasm_set_pi_gains(
    simulator,
    1.5707963267948966,
    1130.9733552923256,
    0.5,
    50.0,
  );
  advance(0.1);
  wasm._foc_wasm_set_speed_ref(simulator, 70.0);
  advance(0.8);

  const steadySpeedSamples = samplesBetween(0.7, 0.9);
  const steadySpeed = mean(steadySpeedSamples, field.speed);
  const steadySpeedError = Math.abs(steadySpeed - 70.0);
  record(
    "speed reference convergence",
    steadySpeedSamples.length > 0 &&
      steadySpeedSamples.every((sample) => sample.finite) &&
      steadySpeedError < 0.7,
    {
      reference_rad_s: 70.0,
      measured_rad_s: steadySpeed,
      steady_error_rad_s: steadySpeedError,
    },
  );

  const beforeLoadSamples = samplesBetween(0.8, 0.9);
  const speedBeforeLoad = mean(beforeLoadSamples, field.speed);
  const iqBeforeLoad = mean(beforeLoadSamples, field.iq);
  wasm._foc_wasm_set_load_torque(simulator, 0.2);
  advance(0.6);

  const transientSamples = samplesBetween(0.9, 1.1);
  const recoverySamples = samplesBetween(1.3, 1.5);
  const transientMinimum = Math.min(
    ...transientSamples.map((sample) => sample.values[field.speed]),
  );
  const transientIqPeak = Math.max(
    ...transientSamples.map((sample) => sample.values[field.iq]),
  );
  const iqSpike = transientIqPeak - iqBeforeLoad;
  const recoveredSpeed = mean(recoverySamples, field.speed);
  const recoveryError = Math.abs(recoveredSpeed - 70.0);
  record(
    "load torque dip, Iq response, and recovery",
    transientSamples.length > 0 &&
      recoverySamples.length > 0 &&
      transientSamples.every((sample) => sample.finite) &&
      recoverySamples.every((sample) => sample.finite) &&
      transientMinimum < speedBeforeLoad - 0.05 &&
      iqSpike > 0.05 &&
      recoveryError < 3.5,
    {
      load_step_nm: 0.2,
      speed_before_rad_s: speedBeforeLoad,
      transient_min_rad_s: transientMinimum,
      iq_before_a: iqBeforeLoad,
      iq_peak_a: transientIqPeak,
      iq_spike_a: iqSpike,
      recovered_rad_s: recoveredSpeed,
      recovery_error_rad_s: recoveryError,
    },
  );

  // Remove the load after confirming recovery, then hand over to the settled SMO.
  wasm._foc_wasm_set_load_torque(simulator, 0.0);
  advance(0.1);
  wasm._foc_wasm_set_pi_gains(
    simulator,
    1.5707963267948966,
    1130.9733552923256,
    0.04,
    0.12,
  );
  wasm._foc_wasm_set_sensorless_mode(simulator, true);
  advance(0.4);

  const sensorlessSamples = samplesBetween(1.6001, 2.0);
  const settledAngleSamples = samplesBetween(1.99, 2.0);
  const angleError = (sample) =>
    Math.abs(
      wrappedAngleDifference(
        sample.values[field.thetaHat],
        sample.values[field.theta],
      ),
    );
  const peakAngleError = Math.max(...sensorlessSamples.map(angleError));
  const settledMaxAngleError = Math.max(...settledAngleSamples.map(angleError));
  const settledSpeed = mean(samplesBetween(1.9, 2.0), field.speed);
  record(
    "sensorless SMO handoff and settled angle tracking",
    sensorlessSamples.length > 0 &&
      settledAngleSamples.length > 0 &&
      sensorlessSamples.every(
        (sample) => sample.finite && sample.values[field.smoEnabled] === 1.0,
      ) &&
      peakAngleError < (10.0 * Math.PI) / 180.0 &&
      settledMaxAngleError < (3.0 * Math.PI) / 180.0 &&
      Math.abs(settledSpeed - 70.0) < 3.0,
    {
      handoff_peak_angle_error_deg: (peakAngleError * 180.0) / Math.PI,
      settled_max_angle_error_deg:
        (settledMaxAngleError * 180.0) / Math.PI,
      settled_speed_rad_s: settledSpeed,
      settled_speed_error_rad_s: Math.abs(settledSpeed - 70.0),
    },
  );

  const simulatedTime = telemetry[field.time];
  record(
    "two seconds of finite telemetry",
    telemetryCount === 15 &&
      Math.abs(simulatedTime - 2.0) < 1.0e-8 &&
      finiteSampleCount === samples.length,
    {
      simulated_time_s: simulatedTime,
      telemetry_values: telemetryCount,
      samples: samples.length,
      finite_samples: finiteSampleCount,
    },
  );

  for (const result of results) {
    console.log(
      `${result.passed ? "PASS" : "FAIL"} ${result.name}: ${JSON.stringify(result.metrics)}`,
    );
  }
  const passedCount = results.filter((result) => result.passed).length;
  console.log(`SUMMARY ${passedCount}/${results.length} checks passed`);
  if (passedCount !== results.length) process.exitCode = 1;
} finally {
  wasm._foc_wasm_destroy(simulator);
}
