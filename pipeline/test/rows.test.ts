import { describe, expect, it } from "vitest";
import { episodeRow, firstLabel, frameRows, isManifest, labelRow, parseReview, type Episode, type Manifest } from "../src/rows";

const ep: Episode = {
  id: "e1", source: "robot", policy_version: 2, time: "2026-12-05T01:00:00+00:00",
  block: { colour: "red", kind: "brick_2x3", x: -200, y: 300, angle: 0, top: 38.4 },
  target: { x: -200, y: 600, angle: 0 }, correction: { dx: 1, dy: -2, angle: 0 },
  outcome: "not_lifted",
  moves: [
    { to: [-199, 298, 53.4, 0, 0], answer: "arrived", sent_at: "2026-12-05T01:00:01+00:00", done_at: "2026-12-05T01:00:03+00:00" },
    { to: [-199, 298, 3.4, 1, 0], answer: "arrived", sent_at: "2026-12-05T01:00:03.500+00:00", done_at: "2026-12-05T01:00:05+00:00" },
  ],
  cause: "", labelled_by: "judge", note: "", truth: null, batch_id: "robot-20261205-010000", ended_at: "2026-12-05T01:00:06+00:00",
};
const m: Manifest = {
  schema_version: 2, kind: "episode", episode_id: "e1", source: "robot", mcap: "raw/robot/2026-12-05/e1/episode.mcap",
  episode: "raw/robot/2026-12-05/e1/episode.json", images: ["raw/robot/2026-12-05/e1/images/after-cam_a.jpg"],
};

describe("rows", () => {
  it("only manifests under raw/ trigger processing", () => {
    expect(isManifest("raw/robot/2026-12-05/e1/manifest.json")).toBe(true);
    expect(isManifest("raw/robot/2026-12-05/e1/episode.json")).toBe(false);
    expect(isManifest("processed/e1/manifest.json")).toBe(false);
  });

  it("an episode row holds the attempt's facts, its batch and where its files are", () => {
    const row = episodeRow(ep, m);
    expect(row.raw_prefix).toBe("raw/robot/2026-12-05/e1/");
    expect(row.batch_id).toBe("robot-20261205-010000");
    expect(row.mcap).toBe("raw/robot/2026-12-05/e1/episode.mcap");
    expect(row).not.toHaveProperty("outcome");
  });

  it("an episode row holds a stack step's task, level, surface, place correction and the blocks seen after it", () => {
    const step: Episode = {
      ...ep, task: "stack", level: 3, stack_id: "s1", target: { x: -200, y: 440, angle: 0, surface: 153.6 },
      place: { dx: 1, dy: -1, angle: 0, press: 2 }, seen: [{ kind: "off_white_2x4", x: -201, y: 441, top: 192 }],
    };
    const row = episodeRow(step, m);
    expect([row.task, row.level, row.stack_id, row.target_surface]).toEqual(["stack", 3, "s1", 153.6]);
    expect([row.place_dx, row.place_dy, row.place_angle, row.place_press]).toEqual([1, -1, 0, 2]);
    expect(row.seen).toEqual(step.seen);
    expect(episodeRow(ep, m).level).toBeNull();
  });

  it("frames carry each move's timestamps and chain the state to the previous action", () => {
    const f = frameRows(ep);
    expect(f[0].timestamp).toBe(1);
    expect(f[1].timestamp).toBe(3.5);
    expect(f[1].done_at).toBe("2026-12-05T01:00:05+00:00");
    expect(f[1].observation_state).toEqual(ep.moves[0].to);
    expect(f[1].next_done).toBe(true);
  });

  it("the first label comes from the attempt and carries the reward", () => {
    const row = labelRow(firstLabel({ ...ep, outcome: "placed" }));
    expect(row).toMatchObject({ episode_id: "e1", outcome: "placed", reward: 1, labelled_by: "judge", labelled_at: ep.ended_at });
  });

  it("a review outside the cause list becomes unknown", () => {
    const r = parseReview('Sure: {"suggested_cause": "gremlins", "confidence": 3}', "e1", "m", null, "t");
    expect(r.suggested_cause).toBe("unknown");
    expect(r.confidence).toBe(1);
  });

  it("a review keeps a listed cause and its other issues", () => {
    const r = parseReview('{"suggested_cause":"seal_fail","confidence":0.7,"observations":"cup tilted","other_issues":["glare"]}', "e1", "m", null, "t");
    expect(r).toMatchObject({ suggested_cause: "seal_fail", confidence: 0.7, observations: "cup tilted", other_issues: ["glare"] });
  });
});
