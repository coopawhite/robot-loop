import assert from "node:assert/strict";
import test from "node:test";
import { robotState } from "./robot_state.js";
import worker from "./worker.js";
import { validSample, sampleStatus, urdfAngles } from "./public/dashboard/robot/state.js";

const pose = (age = 0) => ({
  version: 1, source: "robot", captured_at: new Date(Date.now() - age).toISOString(),
  joints_deg: [10, 20, -30, 40, -50, 60],
});
function environment() {
  let saved = null;
  let revision = 0;
  return {
    ROBOT_TELEMETRY_TOKEN: "test-only",
    BUCKET: {
      async get() {
        if (!saved) return null;
        const snapshot = structuredClone(saved);
        return { etag: String(revision), json: async () => snapshot };
      },
      async put(key, value, options) {
        assert.equal(key, "live/robot-state.json");
        if (options.onlyIf.etagMatches !== undefined && options.onlyIf.etagMatches !== String(revision)) return null;
        if (options.onlyIf.etagDoesNotMatch === "*" && saved) return null;
        saved = JSON.parse(value);
        revision++;
        return { etag: String(revision) };
      },
    },
  };
}
const request = (sample, token = "test-only") => new Request("https://example.test/api/robot-state", {
  method: "POST", headers: { authorization: `Bearer ${token}` },
  body: typeof sample === "string" ? sample : JSON.stringify(sample),
});
const get = () => new Request("https://example.test/api/robot-state");

test("invalid measured samples never reach the viewer", () => {
  assert.equal(validSample(pose()), true);
  for (const sample of [
    null, {}, { ...pose(), source: "simulation" }, { ...pose(), captured_at: "today" },
    { ...pose(), captured_at: 0 }, { ...pose(), joints_deg: [1, 2, 3] },
    { ...pose(), joints_deg: [1, 2, 3, 4, 5, "6"] },
    { ...pose(), joints_deg: [1, 2, 3, 4, 5, Infinity] },
    { ...pose(), joints_deg: [1, 2, 3, 4, 5, NaN] },
    { ...pose(), joints_deg: [1, 2, 3, 4, 5, 721] },
  ]) assert.equal(validSample(sample), false);
});

test("age uses capture time; a recent retransmission cannot make an old pose live", () => {
  const now = Date.now();
  const old = { ...pose(6000), received_at: new Date(now).toISOString() };
  assert.equal(sampleStatus(null, now), "waiting");
  assert.equal(sampleStatus(pose(), now), "live");
  assert.equal(sampleStatus(old, now), "stale");
  assert.equal(sampleStatus(pose(-10000), now), "clock-error");
});

test("FANUC J3 coupling and radians preserve every other axis", () => {
  const result = urdfAngles([90, 30, -45, 180, -90, 360]);
  const expected = [Math.PI / 2, Math.PI / 6, -Math.PI / 12, Math.PI, -Math.PI / 2, 2 * Math.PI];
  result.forEach((angle, i) => assert.ok(Math.abs(angle - expected[i]) < 1e-12));
});

test("publisher authentication fails closed without touching storage", async () => {
  const env = { BUCKET: { get() { assert.fail("must not access storage"); } } };
  assert.equal((await robotState(request(pose()), env)).status, 503);
  env.ROBOT_TELEMETRY_TOKEN = "secret";
  assert.equal((await robotState(request(pose(), "wrong"), env)).status, 401);
});

test("public reads are empty until publishing, then expose only sanitized sample fields", async () => {
  const env = environment();
  assert.equal((await robotState(get(), env)).status, 204);
  const sample = { ...pose(), extra: "must not be public" };
  assert.equal((await robotState(request(sample), env)).status, 200);
  const response = await robotState(get(), env);
  assert.equal(response.headers.get("cache-control"), "no-store");
  const result = await response.json();
  assert.deepEqual(result.joints_deg, sample.joints_deg);
  assert.equal(result.captured_at, sample.captured_at);
  assert.equal(result.extra, undefined);
  assert.ok(result.received_at);
});

test("malformed, oversized, old and future uploads preserve last good data", async () => {
  const env = environment();
  const original = pose(100);
  await robotState(request(original), env);
  for (const [sample, status] of [
    ["{", 400], [" ".repeat(4097), 413], [pose(31000), 400],
    [pose(-5000), 400], [{ ...pose(), joints_deg: [1] }, 400], [pose(1000), 409],
    [original, 409],
  ]) assert.equal((await robotState(request(sample), env)).status, status);
  assert.equal((await (await robotState(get(), env)).json()).captured_at, original.captured_at);
});

test("conditional writes prevent concurrent publishers from overwriting a winner", async () => {
  const env = environment();
  await robotState(request(pose(1000)), env);
  const results = await Promise.all([pose(500), pose(100)].map(sample => robotState(request(sample), env)));
  assert.deepEqual(results.map(r => r.status).sort(), [200, 409]);
});

test("Worker routes the endpoint and contains storage failures", async () => {
  const response = await worker.fetch(get(), { BUCKET: { get() { throw new Error("storage unavailable"); } } });
  assert.equal(response.status, 503);
  assert.equal((await robotState(new Request(get(), { method: "DELETE" }), environment())).status, 405);
});
