// FANUC measured joint samples, shared by the viewer and telemetry API.
export const STALE_MS = 5000;

export function validSample(sample) {
  return sample !== null && typeof sample === "object" &&
    sample.version === 1 && sample.source === "robot" &&
    typeof sample.captured_at === "string" &&
    /^\d{4}-\d\d-\d\dT\d\d:\d\d:\d\d(?:\.\d{1,3})?Z$/.test(sample.captured_at) &&
    Number.isFinite(Date.parse(sample.captured_at)) &&
    Array.isArray(sample.joints_deg) && sample.joints_deg.length === 6 &&
    sample.joints_deg.every(value => typeof value === "number" && Number.isFinite(value) && Math.abs(value) <= 720);
}

export function urdfAngles(joints) {
  return joints.map((value, index) => (value + (index === 2 ? joints[1] : 0)) * Math.PI / 180);
}

export function sampleStatus(sample, now = Date.now()) {
  if (!sample) return "waiting";
  const age = now - Date.parse(sample.captured_at);
  if (age < -1000) return "clock-error";
  return age > STALE_MS ? "stale" : "live";
}
