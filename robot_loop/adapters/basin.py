"""Reads episodes and reviews from the Iceberg tables with Basin SQL over HTTPS.

Needs R2_ACCOUNT_ID, R2_BUCKET and WRANGLER_BASIN_SQL_AUTH_TOKEN.
"""

import json
import os
import sys
import urllib.error
import urllib.request

from robot_loop.domain.model import TASKS, Block, Correction, Episode, Review, Target

URL = "https://api.sql.cloudflarestorage.com/api/v1/accounts/{account}/basin-sql/query/{bucket}"


def quote(value: str) -> str:
    return "'" + value.replace("'", "''") + "'"


LATEST_LABELS = (
    "SELECT episode_id, outcome, cause, labelled_by, note FROM robot.labels "
    "QUALIFY row_number() OVER (PARTITION BY episode_id ORDER BY labelled_at DESC) = 1"
)


def episodes_sql(since, sources, episode_id) -> str:
    """Each attempt with its newest label."""
    where = []
    if since:
        where.append(f"e.started_at >= TIMESTAMP {quote(since.replace('T', ' ')[:19])}")
    if sources:
        where.append(f"e.source IN ({', '.join(quote(s) for s in sources)})")
    if episode_id:
        where.append(f"e.episode_id = {quote(episode_id)}")
    clause = f" WHERE {' AND '.join(where)}" if where else ""
    return (
        "SELECT e.*, l.outcome, l.cause, l.labelled_by, l.note FROM robot.episodes e "
        f"JOIN ({LATEST_LABELS}) l ON l.episode_id = e.episode_id{clause}"
    )


def episode_from_row(row: dict) -> Episode:
    """One `robot.episodes` row as an Episode; the table keeps a move count, not the moves."""
    truth, seen = row.get("truth"), row.get("seen")
    return Episode(
        id=row["episode_id"],
        source=row["source"],
        policy_version=int(row["policy_version"]),
        time=str(row["started_at"]).replace(" ", "T"),
        block=Block(
            row["block_colour"], row["block_kind"], float(row["block_x"]),
            float(row["block_y"]), float(row["block_angle"]), float(row["block_top"]),
        ),
        target=Target(
            float(row["target_x"]), float(row["target_y"]), float(row["target_angle"]),
            float(row.get("target_surface") or 0.0),
        ),
        correction=Correction(
            float(row["correction_dx"]), float(row["correction_dy"]), float(row["correction_angle"])
        ),
        place=Correction(*(float(row.get(f"place_{k}") or 0.0) for k in ("dx", "dy", "angle", "press"))),
        task=row.get("task") or "place",
        level=int(row.get("level") or 0),
        stack_id=row.get("stack_id") or "",
        seen=json.loads(seen) if isinstance(seen, str) else (seen or []),
        outcome=row["outcome"],
        cause=row.get("cause") or "",
        labelled_by=row["labelled_by"],
        note=row.get("note") or "",
        truth=json.loads(truth) if isinstance(truth, str) else truth,
        batch_id=row.get("batch_id") or "",
        ended_at=str(row.get("ended_at") or "").replace(" ", "T"),
    )


def review_from_row(row: dict) -> Review:
    return Review(
        row["episode_id"],
        row["suggested_cause"],
        float(row.get("confidence") or 0.0),
        row.get("observations") or "",
    )


def newest_per_episode(rows: list[dict], time_key: str) -> list[dict]:
    newest = {}
    for r in rows:
        k = r["episode_id"]
        if k not in newest or str(r[time_key]) >= str(newest[k][time_key]):
            newest[k] = r
    return list(newest.values())


class BasinReader:
    def __init__(self, token=None, account=None, bucket=None):
        self.token = token or os.environ["WRANGLER_BASIN_SQL_AUTH_TOKEN"]
        account = account or os.environ["R2_ACCOUNT_ID"]
        bucket = bucket or os.environ.get("R2_BUCKET", "robot-loop")
        self.url = URL.format(account=account, bucket=bucket)

    def query(self, sql: str) -> list[dict]:
        req = urllib.request.Request(
            self.url,
            data=json.dumps({"query": sql}).encode(),
            headers={
                "Authorization": f"Bearer {self.token}",
                "Content-Type": "application/json",
                "User-Agent": "robot-loop",  # Cloudflare answers error 1010 to urllib's default
            },
        )
        try:
            with urllib.request.urlopen(req, timeout=60) as resp:
                return json.load(resp)["result"]["rows"]
        except urllib.error.HTTPError as e:
            raise RuntimeError(f"Basin SQL {e.code}: {e.read()[:300].decode()}") from None

    def episodes(self, since=None, sources=(), episode_id=None) -> list[Episode]:
        rows = newest_per_episode(self.query(episodes_sql(since, sources, episode_id)), "started_at")
        kept, skipped = [], {}
        for row in rows:
            task = row.get("task") or "place"
            if task not in TASKS:
                skipped[task] = skipped.get(task, 0) + 1
                continue
            kept.append(episode_from_row(row))
        for task, n in sorted(skipped.items()):
            print(f"skipped {n} rows with task {task}", file=sys.stderr)
        return kept

    def reviews(self, since=None) -> list[Review]:
        rows = self.query("SELECT * FROM robot.reviews")
        return [review_from_row(r) for r in newest_per_episode(rows, "reviewed_at")]
