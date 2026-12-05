// The team site Worker: static files from public/, plus the measurements API backed by R2.
import { robotState } from "./robot_state.js";
const SECTIONS = ["controller", "sheet", "stack", "cameras", "blocks", "rules", "lighting"];
const PHOTO_TYPES = { "image/jpeg": "jpg", "image/png": "png", "image/webp": "webp", "image/heic": "heic" };
const MAX_JSON = 100_000;
const MAX_PHOTO = 10_000_000;

const json = (body, status = 200) => Response.json(body, { status, headers: { "cache-control": "no-store" } });
const stamp = () => new Date().toISOString().replace(/[-:.]/g, "");

async function newest(bucket, section) {
  const keys = [];
  let cursor;
  do {
    const page = await bucket.list({ prefix: "measurements/", cursor });
    keys.push(...page.objects.map((o) => o.key).filter((k) => k.endsWith(`/${section}.json`)));
    cursor = page.truncated ? page.cursor : undefined;
  } while (cursor);
  const key = keys.sort().at(-1);
  return key ? (await bucket.get(key)).json() : null;
}

async function save(request, bucket) {
  const text = await request.text();
  if (text.length > MAX_JSON) return json({ error: "too large" }, 413);
  let doc;
  try {
    doc = JSON.parse(text);
  } catch {
    return json({ error: "not JSON" }, 400);
  }
  const by = typeof doc.by === "string" ? doc.by.trim().slice(0, 80) : "";
  if (!SECTIONS.includes(doc.section) || !by || typeof doc.values !== "object" || doc.values === null) {
    return json({ error: "needs section, by and values" }, 400);
  }
  const at = new Date().toISOString();
  const saved = { section: doc.section, by, at, values: doc.values };
  await bucket.put(`measurements/${stamp()}/${doc.section}.json`, JSON.stringify(saved), {
    httpMetadata: { contentType: "application/json" },
  });
  return json(saved);
}

async function upload(request, bucket) {
  const type = request.headers.get("content-type");
  const body = await request.arrayBuffer();
  if (!(type in PHOTO_TYPES) || body.byteLength > MAX_PHOTO || body.byteLength === 0) {
    return json({ error: "send a jpeg, png, webp or heic under 10 MB" }, 400);
  }
  const name = `${stamp()}-${crypto.randomUUID().slice(0, 8)}.${PHOTO_TYPES[type]}`;
  await bucket.put(`measurements/photos/${name}`, body, { httpMetadata: { contentType: type } });
  return json({ photo: name });
}

async function photo(name, bucket) {
  const object = await bucket.get(`measurements/photos/${name}`);
  if (!object) return new Response("not found", { status: 404 });
  return new Response(object.body, {
    headers: { "content-type": object.httpMetadata.contentType, "x-content-type-options": "nosniff" },
  });
}

export default {
  async fetch(request, env) {
    const { pathname } = new URL(request.url);
    const post = request.method === "POST";
    if (pathname === "/api/robot-state") {
      try {
        return await robotState(request, env);
      } catch {
        return json({ error: "telemetry storage unavailable" }, 503);
      }
    }
    if (pathname === "/api/measurements" && request.method === "GET") {
      const entries = await Promise.all(SECTIONS.map(async (s) => [s, await newest(env.BUCKET, s)]));
      return json(Object.fromEntries(entries));
    }
    if (pathname === "/api/measurements" && post) return save(request, env.BUCKET);
    if (pathname === "/api/photos" && post) return upload(request, env.BUCKET);
    if (pathname.startsWith("/api/photos/") && request.method === "GET") {
      return photo(pathname.slice("/api/photos/".length), env.BUCKET);
    }
    return env.ASSETS.fetch(request);
  },
};
