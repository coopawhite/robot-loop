// Queue consumer: turns each raw episode bundle in R2 into table rows and an AI review.
import { episodeRow, firstLabel, frameRows, isManifest, labelRow, parseReview, reviewPrompt, type Episode, type Label, type Manifest } from "./rows";

interface Env {
  BUCKET: R2Bucket;
  AI: Ai;
  EPISODES: { send(records: object[]): Promise<void> };
  FRAMES: { send(records: object[]): Promise<void> };
  LABELS: { send(records: object[]): Promise<void> };
  REVIEWS: { send(records: object[]): Promise<void> };
  VISION_MODEL: string;
  TEXT_MODEL: string;
}
interface R2Event { action: string; bucket: string; object: { key: string } }

function base64(bytes: ArrayBuffer): string {
  const view = new Uint8Array(bytes);
  let s = "";
  for (let i = 0; i < view.length; i += 0x8000) s += String.fromCharCode(...view.subarray(i, i + 0x8000));
  return btoa(s);
}

// Meta's licence for the vision model is accepted once per account by sending the prompt "agree".
async function runVision(env: Env, input: object): Promise<any> {
  try {
    return await env.AI.run(env.VISION_MODEL as any, input as any);
  } catch (err) {
    if (!String(err).toLowerCase().includes("agree")) throw err;
    await env.AI.run(env.VISION_MODEL as any, { prompt: "agree" } as any);
    return await env.AI.run(env.VISION_MODEL as any, input as any);
  }
}

async function review(env: Env, ep: Episode, m: Manifest) {
  const prompt = reviewPrompt(ep);
  const after = (m.images ?? []).find((k) => k.includes("after"));
  const obj = after ? await env.BUCKET.get(after) : null;
  if (obj) {
    const image = `data:image/jpeg;base64,${base64(await obj.arrayBuffer())}`;
    const out = await runVision(env, { messages: [{ role: "user", content: prompt }], image });
    return parseReview(String(out.response ?? ""), ep.id, env.VISION_MODEL, after!, new Date().toISOString());
  }
  const out = (await env.AI.run(env.TEXT_MODEL as any, { messages: [{ role: "user", content: prompt }] } as any)) as any;
  const text = typeof out.response === "string" ? out.response : JSON.stringify(out.response ?? "");
  return parseReview(text, ep.id, env.TEXT_MODEL, null, new Date().toISOString());
}

async function handle(env: Env, key: string) {
  const manifest = await (await env.BUCKET.get(key))?.json<Manifest>();
  if (!manifest) throw new Error(`manifest missing: ${key}`);
  if (manifest.kind === "label") {
    const label = await (await env.BUCKET.get(manifest.label!))?.json<Label>();
    if (!label) throw new Error(`label missing: ${manifest.label}`);
    await env.LABELS.send([labelRow(label)]);
    return;
  }
  const ep = await (await env.BUCKET.get(manifest.episode!))?.json<Episode>();
  if (!ep) throw new Error(`episode missing: ${manifest.episode}`);
  await env.EPISODES.send([episodeRow(ep, manifest)]);
  await env.FRAMES.send(frameRows(ep));
  await env.LABELS.send([labelRow(firstLabel(ep))]);
  if (ep.outcome !== "placed") await env.REVIEWS.send([await review(env, ep, manifest)]);
}

export default {
  async queue(batch: MessageBatch<R2Event>, env: Env) {
    for (const message of batch.messages) {
      const key = message.body?.object?.key ?? "";
      if (!isManifest(key)) { message.ack(); continue; }
      try { await handle(env, key); message.ack(); }
      catch (err) { console.error(key, err); message.retry({ delaySeconds: 30 }); }
    }
  },
} satisfies ExportedHandler<Env, R2Event>;
