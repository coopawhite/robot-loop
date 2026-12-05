"use strict";
const repoURL = "https://github.com/coopawhite/robot-loop";
const snapshotURL = new URLSearchParams(window.location.search).get("source") === "local"
  ? "data.json" : "https://raw.githubusercontent.com/coopawhite/robot-loop/dashboard-data/data.json";
let snapshot = null;
let fetchError = false;
let renderedVersion = null;

function el(tag, text, cls) {
  const node = document.createElement(tag);
  if (text !== undefined && text !== null) node.textContent = String(text);
  if (cls) node.className = cls;
  return node;
}
function safeURL(value) {
  try {
    const u = new URL(value);
    return u.protocol === "https:" && u.hostname === "github.com" && !u.username && !u.password
      ? u.href : null;
  } catch { return null; }
}
function link(text, url) {
  const href = safeURL(url);
  const node = el(href ? "a" : "span", text);
  if (href) { node.href = href; node.target = "_blank"; node.rel = "noopener noreferrer"; }
  return node;
}
function date(value) {
  if (!value || !Number.isFinite(Date.parse(value))) return "Unknown";
  return new Date(value).toLocaleString([], {dateStyle: "medium", timeStyle: "medium"});
}
function stamp(value) {
  const node = el("time", date(value));
  if (value) { node.dateTime = value; node.title = value; }
  return node;
}
function refs(parent, numbers, kind = "issues") {
  const row = el("div", null, "refs");
  for (const n of numbers) row.append(link(`#${n}`, `${repoURL}/${kind}/${Number(n)}`));
  parent.append(row);
}
function tag(text, cls = "") { return el("span", text, `tag ${cls}`); }
function fill(id, values, render, empty = "No matching evidence in this snapshot.") {
  const root = document.getElementById(id);
  root.replaceChildren(...(values.length ? values.map(render) : [el("p", empty, "empty")]));
}
function itemCard(item) {
  const card = el("article", null, "card");
  card.append(tag(`${item.kind} #${item.number}`), tag(item.state, item.state === "merged" ? "good" : ""));
  if (item.kind === "PR" && item.state === "open") {
    card.append(tag(item.draft ? "draft" : "open for review"));
    card.append(tag(`Git: ${item.mergeability}`, item.mergeability === "conflicting" ? "warn" : ""));
  }
  const title = el("h3"); title.append(link(item.title, item.url)); card.append(title);
  card.append(el("p", `${item.kind === "PR" ? "PR author" : "Issue author"}: ${item.author}`, "byline"));
  card.append(el("p", `Explicit ${item.kind === "PR" ? "PR" : "issue"} assignees: ${item.assignees.join(", ") || "None"}`));
  if (item.requested_mentions.length) card.append(el("p", `Body mentions / requested-to: ${item.requested_mentions.join(", ")} · acceptance or start not established`, "muted"));
  if (item.inferred_owners?.length) {
    const p = el("p", "Inferred connection only: ", "muted");
    item.inferred_owners.forEach((owner, i) => {
      if (i) p.append(document.createTextNode("; "));
      p.append(link(`${owner.login} — ${owner.basis}`, owner.url));
    });
    card.append(p);
  }
  if (item.summary) card.append(el("p", item.summary, "muted"));
  const updated = el("div", "Record updated: ", "byline"); updated.append(stamp(item.updated_at)); card.append(updated);
  if (item.merged_at) { const merged = el("div", "Merged: ", "byline"); merged.append(stamp(item.merged_at)); card.append(merged); }
  if (item.labels.length) { const row = el("div"); item.labels.forEach(l => row.append(tag(l))); card.append(row); }
  if (item.kind === "PR" && item.state === "open") {
    card.append(el("p", `${item.head} → ${item.base} · merge state: ${item.mergeable_state}`, "byline"));
    const files = el("details"); files.append(el("summary", `${item.files.length} changed files${item.files_complete ? "" : " · list incomplete"}`));
    item.files.forEach(f => files.append(el("div", f))); card.append(files);
  }
  return card;
}
function health() {
  const root = document.getElementById("health");
  const age = snapshot?.last_success ? (Date.now() - Date.parse(snapshot.last_success)) / 1000 : Infinity;
  const stale = age > 900;
  const failed = fetchError || snapshot?.health === "error";
  root.className = failed ? "error" : stale ? "warn" : "ok";
  root.textContent = fetchError ? "Snapshot fetch failed · retaining this browser’s last displayed data. Check the Dashboard snapshot workflow on GitHub." :
    snapshot?.health === "error" ? snapshot.error :
    !snapshot?.data ? "No successful collection yet. Run the collector to create a snapshot." :
    stale ? `Stale snapshot · last success ${date(snapshot.last_success)}. Collection may not be running.` :
    "Snapshot current · read-only GitHub evidence";
  document.getElementById("snapshot-meta").textContent =
    `Last success: ${date(snapshot?.last_success)} · Last attempt: ${date(snapshot?.last_attempt)} · Times shown in your browser timezone` +
    (snapshot?.data ? ` · Remote main: ${snapshot.data.main_sha.slice(0, 12)}` : "");
}
function filterIssues() {
  const q = document.getElementById("issue-filter").value.toLowerCase().replace(/^#/, "");
  const issues = snapshot?.data?.issues || [];
  fill("issue-list", issues.filter(i => JSON.stringify(i).toLowerCase().includes(q)), itemCard);
}
function roadmapRow(item) {
  const row = el("li");
  row.append(link(`#${item.number} · ${item.title}`, item.url));
  const meta = el("div", null, "byline");
  meta.append(tag(item.state, item.state === "merged" ? "good" : ""));
  if (item.labels.includes("blocked")) meta.append(tag("blocked", "warn"));
  if (item.kind === "PR" && item.state === "open") {
    meta.append(tag(item.draft ? "draft" : "open for review"),
      tag(`Git: ${item.mergeability}`, item.mergeability === "conflicting" ? "warn" : ""));
    meta.append(document.createTextNode(`Author: ${item.author} · `));
  }
  meta.append(document.createTextNode(`Assignees: ${item.assignees.join(", ") || "None"}`));
  row.append(meta);
  return row;
}
function filterRoadmap() {
  const data = snapshot?.data;
  if (!data) return;
  const query = document.getElementById("roadmap-filter").value.trim().toLowerCase().replace(/^#/, "");
  const focus = document.getElementById("roadmap-focus").value;
  const issueMap = new Map(data.issues.map(i => [i.number, i]));
  const prMap = new Map(data.pulls.map(p => [p.number, p]));
  const streams = data.roadmap.map(stream => {
    const issues = stream.open_issues.map(n => issueMap.get(n)).filter(Boolean)
      .sort((a, b) => Number(b.labels.includes("blocked")) - Number(a.labels.includes("blocked")) ||
        Number(Boolean(a.assignees.length)) - Number(Boolean(b.assignees.length)) || a.number - b.number);
    const prs = (stream.open_prs || stream.prs).map(n => prMap.get(n)).filter(Boolean);
    return {stream, issues, prs};
  }).filter(({stream, issues, prs}) => {
    const text = [stream.title, stream.goal, stream.id, ...issues.map(i =>
      `${i.number} ${i.title} ${i.assignees.join(" ")} ${i.labels.join(" ")}`),
      ...prs.map(p => `${p.number} ${p.title} ${p.author} ${p.assignees.join(" ")}`)].join(" ").toLowerCase();
    return text.includes(query) && (focus === "all" ||
      focus === "open" && (issues.length || prs.length) ||
      focus === "blocked" && issues.some(i => i.labels.includes("blocked")) ||
      focus === "unassigned" && issues.some(i => !i.assignees.length));
  });
  document.getElementById("roadmap-count").textContent =
    `${streams.length} of ${data.roadmap.length} workstreams · filters select whole workstreams`;
  fill("roadmap-list", streams, ({stream, issues, prs}) => {
    const card = el("article", null, "card");
    card.id = `workstream-${stream.id}`;
    card.append(tag(stream.state, issues.length || prs.length ? "warn" : ""),
      el("h3", stream.title), el("p", stream.goal));
    const counts = el("div");
    counts.append(tag(`${issues.length} open issues`), tag(`${prs.length} open PRs`));
    const blocked = issues.filter(i => i.labels.includes("blocked")).length;
    const unassigned = issues.filter(i => !i.assignees.length).length;
    if (blocked) counts.append(tag(`${blocked} labelled blocked`, "warn"));
    if (unassigned) counts.append(tag(`${unassigned} unassigned`, "warn"));
    card.append(counts, el("p", stream.phases, "muted"));
    card.append(el("h4", "Open issue gates"));
    if (issues.length) {
      const list = el("ul", null, "roadmap-items");
      list.append(...issues.map(roadmapRow)); card.append(list);
    } else card.append(el("p", "No open linked issues; verification remains unknown.", "muted"));
    if (prs.length) {
      card.append(el("h4", "Open PRs"));
      const list = el("ul", null, "roadmap-items");
      list.append(...prs.map(roadmapRow)); card.append(list);
    }
    const closedIssues = stream.closed_issues || data.recent.filter(i =>
      i.kind === "Issue" && stream.issues.includes(i.number));
    const closedPRs = stream.prs.filter(n => !prMap.has(n));
    if (closedIssues.length || closedPRs.length) {
      const history = el("details");
      history.append(el("summary", `Closed issue / PR history (${closedIssues.length + closedPRs.length})`));
      const list = el("ul", null, "roadmap-items");
      list.append(...closedIssues.map(roadmapRow));
      for (const number of closedPRs) {
        const item = data.recent.find(i => i.kind === "PR" && i.number === number);
        if (item) list.append(roadmapRow(item));
        else {
          const row = el("li");
          row.append(link(`PR #${number} · no longer open`, `${repoURL}/pull/${number}`));
          list.append(row);
        }
      }
      history.append(list); card.append(history);
    }
    return card;
  }, "No workstreams match these filters.");
}
function render(data) {
  fill("metrics", [
    [data.pulls.length, "open pull requests"], [data.issues.length, "open issues"],
    [new Set(data.pulls.map(p => p.author)).size, "authors of open PRs"],
    [data.issues.filter(i => i.assignees.length === 0).length, "issues without explicit assignees"]
  ], ([n, text]) => { const x = el("div", null, "metric"); x.append(el("strong", n), el("span", text)); return x; });
  const people = new Set([...data.pulls.map(p => p.author), ...data.issues.flatMap(i => i.assignees)]);
  fill("people-list", [...people].sort(), name => {
    const card = el("article", null, "card"); card.append(tag("Repository evidence"), el("h3", name));
    const prs = data.pulls.filter(p => p.author === name);
    const assigned = data.issues.filter(i => i.assignees.includes(name));
    card.append(el("p", `${prs.length} authored open PRs · ${assigned.length} explicitly assigned open issues`));
    refs(card, prs.map(p => p.number), "pull");
    if (assigned.length) { card.append(el("p", "Assigned issues")); refs(card, assigned.map(i => i.number)); }
    const latest = data.activity.find(a => a.author === name);
    if (latest) {
      const p = el("p", `Latest captured authored event: ${latest.kind} · `, "muted");
      p.append(stamp(latest.timestamp)); card.append(p, link(latest.summary || "Source", latest.url));
    }
    card.append(el("p", "Current work, availability and acceptance are not established.", "muted"));
    return card;
  });
  fill("pr-list", data.pulls, itemCard);
  filterIssues();
  fill("blocker-list", data.blockers, itemCard);
  fill("overlap-list", data.overlaps, overlap => {
    const card = el("article", null, "card"); card.append(tag("Potential overlap", "warn"));
    refs(card, [overlap.left, overlap.right], "pull");
    card.append(el("p", overlap.files.join(" · "), "byline")); return card;
  });
  fill("dependency-list", data.dependencies, note => {
    const card = el("article"); card.append(tag("Reported / heuristic"), link(note.source, note.url), el("p", note.summary)); return card;
  });
  filterRoadmap();
  fill("comment-list", data.comments, comment => {
    const card = el("article"); const head = el("div", null, "byline");
    head.append(tag("Reported"), link(`${comment.author} · ${comment.kind} #${comment.number || "?"}`, comment.url), stamp(comment.updated_at));
    card.append(head, el("p", comment.summary || "(No review text)"));
    if (comment.created_at !== comment.updated_at) card.append(el("p", `Originally created: ${date(comment.created_at)} · timestamp above is last edit`, "byline"));
    return card;
  });
  fill("recent-list", data.recent, itemCard);
  document.getElementById("coverage").textContent = `${data.coverage} Captured ${data.comment_count} recent comments/reviews and ${data.dependency_count} integration excerpts. Roadmap: curated issue anchors + stream labels; PR connections use stream labels or bare # references.`;
}
async function refresh() {
  try {
    const response = await fetch(`${snapshotURL}?t=${Date.now()}`, {cache: "no-store"});
    if (!response.ok) throw new Error("Snapshot unavailable");
    const next = await response.json();
    if (!["ok", "error"].includes(next.health)) throw new Error("Invalid snapshot");
    snapshot = next; fetchError = false;
    if (snapshot.data && renderedVersion !== snapshot.last_success) {
      render(snapshot.data); renderedVersion = snapshot.last_success;
    }
  } catch { fetchError = true; }
  health();
}
if (typeof module !== "undefined") module.exports = {safeURL, el, link};
if (typeof document !== "undefined" && typeof window !== "undefined") {
  document.getElementById("issue-filter").addEventListener("input", filterIssues);
  document.getElementById("roadmap-filter").addEventListener("input", filterRoadmap);
  document.getElementById("roadmap-focus").addEventListener("change", filterRoadmap);
  refresh();
  setInterval(refresh, 15000);
  setInterval(health, 1000);
}
