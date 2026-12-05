// Pure shaping of raw bundles into table rows and a review.

export const CAUSES = [
  "vision_miss", "cup_offset", "seal_fail", "drop_in_carry", "place_offset",
  "move_rejected", "out_of_reach", "handshake_lost", "timeout", "operator_stop", "unknown",
] as const;
export type Cause = (typeof CAUSES)[number];

export interface Move { to: number[]; answer: string; sent_at?: string; done_at?: string }
export interface Episode {
  id: string; source: string; policy_version: number; time: string; ended_at?: string; batch_id?: string;
  block: { colour: string; kind: string; x: number; y: number; angle: number; top: number };
  target: { x: number; y: number; angle: number; surface?: number };
  correction: { dx: number; dy: number; angle: number };
  place?: { dx: number; dy: number; angle: number; press: number };
  task?: string; level?: number; stack_id?: string; seen?: Record<string, unknown>[];
  outcome: string; moves: Move[]; cause: string; labelled_by: string; note: string;
  truth: Record<string, unknown> | null;
}
export interface Label { episode_id: string; outcome: string; cause: string; labelled_by: string; labelled_at: string; note: string }
export interface Manifest {
  schema_version: number; kind?: "episode" | "label"; episode_id: string; source: string;
  episode?: string; mcap?: string; label?: string; images?: string[]; batch_id?: string;
}

export function isManifest(key: string): boolean {
  return key.startsWith("raw/") && key.endsWith("/manifest.json");
}

const seconds = (from: string, to: string) => (Date.parse(to) - Date.parse(from)) / 1000;

export function episodeRow(ep: Episode, m: Manifest) {
  return {
    episode_id: ep.id, batch_id: ep.batch_id || null, source: ep.source, policy_version: ep.policy_version,
    started_at: ep.time, ended_at: ep.ended_at || null,
    block_colour: ep.block.colour, block_kind: ep.block.kind, block_x: ep.block.x, block_y: ep.block.y,
    block_angle: ep.block.angle, block_top: ep.block.top,
    target_x: ep.target.x, target_y: ep.target.y, target_angle: ep.target.angle,
    correction_dx: ep.correction.dx, correction_dy: ep.correction.dy, correction_angle: ep.correction.angle,
    task: ep.task ?? null, level: ep.level ?? null, stack_id: ep.stack_id || null,
    target_surface: ep.target.surface ?? null,
    place_dx: ep.place?.dx ?? null, place_dy: ep.place?.dy ?? null,
    place_angle: ep.place?.angle ?? null, place_press: ep.place?.press ?? null,
    seen: ep.seen ?? null,
    moves: ep.moves.length, truth: ep.truth, images: m.images ?? [], mcap: m.mcap ?? null,
    raw_prefix: (m.episode ?? "").replace(/episode\.json$/, ""),
  };
}

// One frame per move, in LeRobot's column shape; the state is the previous commanded pose.
export function frameRows(ep: Episode) {
  return ep.moves.map((m, i) => ({
    episode_id: ep.id, batch_id: ep.batch_id || null, frame_index: i,
    timestamp: m.sent_at ? seconds(ep.time, m.sent_at) : i,
    sent_at: m.sent_at ?? null, done_at: m.done_at ?? null,
    observation_state: i === 0 ? [ep.block.x, ep.block.y, ep.block.top, 0, ep.block.angle] : ep.moves[i - 1].to,
    action: m.to, answer: m.answer, next_done: i === ep.moves.length - 1,
  }));
}

export function firstLabel(ep: Episode): Label {
  return { episode_id: ep.id, outcome: ep.outcome, cause: ep.cause, labelled_by: ep.labelled_by,
           labelled_at: ep.ended_at || ep.time, note: ep.note };
}

export function labelRow(lb: Label) {
  return { episode_id: lb.episode_id, outcome: lb.outcome, reward: lb.outcome === "placed" ? 1 : 0,
           cause: lb.cause || null, labelled_by: lb.labelled_by, labelled_at: lb.labelled_at, note: lb.note || null };
}

export function reviewPrompt(ep: Episode): string {
  const moves = ep.moves.map((m, i) => `${i + 1}. to ${JSON.stringify(m.to)} -> ${m.answer}`).join("\n");
  return [
    "You review one pick-and-place attempt by a FANUC arm with a suction cup picking printed blocks.",
    `Block seen: ${ep.block.colour} ${ep.block.kind} at x=${ep.block.x.toFixed(1)} y=${ep.block.y.toFixed(1)} mm, top ${ep.block.top} mm.`,
    `Target: x=${ep.target.x.toFixed(1)} y=${ep.target.y.toFixed(1)} mm. Correction applied: dx=${ep.correction.dx.toFixed(1)} dy=${ep.correction.dy.toFixed(1)} mm.`,
    `Moves (x, y, height, cup 0 off 1 grip 2 let go, angle):\n${moves}`,
    `Judged outcome: ${ep.outcome}. Operator note: ${ep.note || "none"}.`,
    `Choose the most likely cause from: ${CAUSES.join(", ")}. Use "unknown" if unsure.`,
    'Reply with only JSON: {"suggested_cause": string, "confidence": number 0 to 1, "observations": string, "other_issues": string[]}',
  ].join("\n");
}

export function parseReview(text: string, episodeId: string, model: string, usedImage: string | null, now: string) {
  let d: Record<string, unknown> = {};
  const match = text.match(/\{[\s\S]*\}/);
  try { d = match ? JSON.parse(match[0]) : {}; } catch { d = {}; }
  const cause = CAUSES.includes(d.suggested_cause as Cause) ? (d.suggested_cause as Cause) : "unknown";
  const conf = typeof d.confidence === "number" ? Math.min(1, Math.max(0, d.confidence)) : 0;
  return {
    episode_id: episodeId, model, reviewed_at: now, suggested_cause: cause, confidence: conf,
    observations: typeof d.observations === "string" ? d.observations : text.slice(0, 2000),
    other_issues: Array.isArray(d.other_issues) ? d.other_issues.filter((x) => typeof x === "string").slice(0, 10) : [],
    used_image: usedImage,
  };
}
