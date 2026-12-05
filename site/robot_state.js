// Latest measured robot pose in R2; only the arm-side publisher holds the write token.
import { validSample } from "./public/dashboard/robot/state.js";

const KEY = "live/robot-state.json";
const MAX_BYTES = 4096;
const json = (body, status = 200) => Response.json(body, {
  status, headers: { "cache-control": "no-store" },
});

async function readBody(request) {
  if (!request.body) throw new Error("empty body");
  const reader = request.body.getReader();
  const chunks = [];
  let length = 0;
  while (true) {
    const { done, value } = await reader.read();
    if (done) break;
    length += value.byteLength;
    if (length > MAX_BYTES) {
      await reader.cancel();
      throw new RangeError("too large");
    }
    chunks.push(value);
  }
  const bytes = new Uint8Array(length);
  let offset = 0;
  for (const chunk of chunks) {
    bytes.set(chunk, offset);
    offset += chunk.byteLength;
  }
  return JSON.parse(new TextDecoder().decode(bytes));
}

export async function robotState(request, env) {
  if (request.method === "GET") {
    const object = await env.BUCKET.get(KEY);
    return object ? json(await object.json()) :
      new Response(null, { status: 204, headers: { "cache-control": "no-store" } });
  }
  if (request.method !== "POST") return json({ error: "GET or POST required" }, 405);
  if (!env.ROBOT_TELEMETRY_TOKEN) return json({ error: "publisher not configured" }, 503);
  if (request.headers.get("authorization") !== `Bearer ${env.ROBOT_TELEMETRY_TOKEN}`) {
    return json({ error: "unauthorized" }, 401);
  }
  let sample;
  try {
    sample = await readBody(request);
  } catch (error) {
    return json({ error: error instanceof RangeError ? "too large" : "invalid JSON" },
      error instanceof RangeError ? 413 : 400);
  }
  if (!validSample(sample)) return json({ error: "invalid measured joint sample" }, 400);
  const captured = Date.parse(sample.captured_at);
  const age = Date.now() - captured;
  if (age < -1000 || age > 30000) return json({ error: "capture time must be recent UTC" }, 400);
  const current = await env.BUCKET.get(KEY);
  if (current && captured <= Date.parse((await current.json()).captured_at)) {
    return json({ error: "sample is not newer" }, 409);
  }
  const saved = {
    version: 1, source: "robot", captured_at: sample.captured_at,
    joints_deg: sample.joints_deg, received_at: new Date().toISOString(),
  };
  const result = await env.BUCKET.put(KEY, JSON.stringify(saved), {
    onlyIf: current ? { etagMatches: current.etag } : { etagDoesNotMatch: "*" },
    httpMetadata: { contentType: "application/json" },
  });
  return result ? json({ accepted: true }) : json({ error: "newer write won; send next sample" }, 409);
}
