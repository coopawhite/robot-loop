import importlib.util
import json
import subprocess
import tempfile
import threading
import unittest
from functools import partial
from pathlib import Path
from unittest.mock import patch
from urllib.error import HTTPError
from urllib.request import Request, urlopen

spec = importlib.util.spec_from_file_location(
    "dashboard", Path(__file__).resolve().parents[1] / "site" / "dashboard.py"
)
dashboard = importlib.util.module_from_spec(spec)
spec.loader.exec_module(dashboard)


def item(number, title="Work", **extra):
    return dict(
        number=number,
        title=title,
        body="",
        state="open",
        user={"login": "author"},
        assignees=[],
        labels=[],
        html_url=f"https://github.com/coopawhite/robot-loop/issues/{number}",
        updated_at="2026-12-05T01:00:00Z",
        created_at="2026-12-04T01:00:00Z",
        **extra,
    )


class DashboardTests(unittest.TestCase):
    def test_collection_cooldown_handles_missing_invalid_and_future_timestamps(self):
        at = "2026-12-05T02:00:00Z"
        for previous, expected in [
            ({}, True),
            ({"last_attempt": None}, True),
            ({"last_attempt": "invalid"}, True),
            ({"last_attempt": "2026-12-05T02:01:00Z"}, True),
            ({"last_attempt": "2026-12-05T01:55:00Z"}, True),
            ({"last_attempt": "2026-12-05T01:59:00Z"}, False),
        ]:
            with self.subTest(previous=previous):
                self.assertEqual(dashboard.collection_due(previous, at, 300), expected)

    def test_activity_burst_keeps_snapshot_and_avoids_api_calls(self):
        with tempfile.TemporaryDirectory() as directory:
            target = Path(directory) / "data.json"
            original = {
                "health": "error",
                "last_attempt": "2026-12-05T01:59:00Z",
                "last_success": "2026-12-05T01:50:00Z",
                "data": {"retained": True},
            }
            target.write_text(json.dumps(original))
            with (
                patch.object(dashboard, "now", return_value="2026-12-05T02:00:00Z"),
                patch.object(dashboard, "fetch_sources") as fetch,
            ):
                self.assertTrue(dashboard.collect(target, min_interval=300))
                fetch.assert_not_called()
                self.assertEqual(json.loads(target.read_text()), original)

    def test_api_errors_report_only_sanitized_categories(self):
        cases = [
            (
                "API rate limit exceeded (HTTP 403) secret-token",
                "GitHub request was rate-limited.",
            ),
            (
                "access denied (HTTP 401) secret-token",
                "GitHub API request failed (HTTP 401).",
            ),
            ("configuration failed: secret-token", "GitHub API request failed."),
        ]
        for stderr, expected in cases:
            with self.subTest(stderr=stderr):
                result = dashboard.subprocess.CompletedProcess([], 1, "", stderr)
                with (
                    patch.object(dashboard.subprocess, "run", return_value=result),
                    self.assertRaises(dashboard.GitHubError) as caught,
                ):
                    dashboard.gh("repos/example/repository/issues")
                self.assertEqual(str(caught.exception), expected)

    def raw(self):
        return {
            "issues": [item(16)],
            "pulls": [],
            "comments": [],
            "review_comments": [],
            "reviews": [],
            "main_sha": "abc",
        }

    def test_authorship_does_not_become_assignment(self):
        raw = self.raw()
        raw["pulls"] = [
            item(
                47,
                "Perception",
                files=["vision.py"],
                mergeable=None,
                mergeable_state="unknown",
            )
        ]
        raw["pulls"][0]["body"] = "Refs #16"
        data = dashboard.build_data(raw, "2026-12-05T02:00:00Z")
        issue = data["issues"][0]
        self.assertEqual(issue["assignees"], [])
        self.assertEqual(issue["inferred_owners"][0]["login"], "author")
        self.assertEqual(
            issue["inferred_owners"][0]["basis"], "Author of referencing open PR #47"
        )
        self.assertEqual(data["pulls"][0]["mergeability"], "unknown")

    def test_merged_is_not_completed_roadmap(self):
        raw = self.raw()
        pr = item(47, "Perception", merged_at="2026-12-05T01:00:00Z")
        pr.update(state="closed", body="Closes #16")
        raw["pulls"] = [pr]
        data = dashboard.build_data(raw, "2026-12-05T02:00:00Z")
        stream = next(s for s in data["roadmap"] if s["id"] == "perception")
        self.assertEqual(stream["state"], "Open issues remain")
        self.assertEqual(data["recent"][0]["state"], "merged")
        self.assertEqual(data["issues"][0]["inferred_owners"], [])

    def test_file_overlap_is_advisory_not_git_conflict(self):
        raw = self.raw()
        raw["pulls"] = [
            item(1, files=["shared.py"], mergeable=True),
            item(2, files=["shared.py"], mergeable=False),
        ]
        data = dashboard.build_data(raw, "2026-12-05T02:00:00Z")
        self.assertEqual(data["overlaps"][0]["files"], ["shared.py"])
        self.assertEqual(data["pulls"][0]["mergeability"], "mergeable")
        self.assertEqual(data["pulls"][1]["mergeability"], "conflicting")

    def test_failure_retains_last_good_snapshot_atomically(self):
        with tempfile.TemporaryDirectory() as directory:
            target = Path(directory) / "data.json"
            with patch.object(dashboard, "fetch_sources", return_value=self.raw()):
                self.assertTrue(dashboard.collect(target))
            good = json.loads(target.read_text())
            with patch.object(
                dashboard, "fetch_sources", side_effect=RuntimeError("secret")
            ):
                self.assertFalse(dashboard.collect(target))
            failed = json.loads(target.read_text())
            self.assertEqual(good["data"], failed["data"])
            self.assertEqual(good["last_success"], failed["last_success"])
            self.assertEqual(failed["health"], "error")
            self.assertNotIn("secret", target.read_text())
            self.assertEqual(list(Path(directory).glob("*.tmp")), [])

    def test_initial_failure_has_explicit_empty_state(self):
        with tempfile.TemporaryDirectory() as directory:
            target = Path(directory) / "data.json"
            with patch.object(dashboard, "fetch_sources", side_effect=RuntimeError()):
                self.assertFalse(dashboard.collect(target))
            result = json.loads(target.read_text())
            self.assertIsNone(result["data"])
            self.assertIsNone(result["last_success"])

    def test_only_local_repository_references_are_inferred(self):
        self.assertEqual(
            dashboard.references(
                "Refs #16 and `#17`, https://github.com/other/repo/issues/99"
            ),
            [16, 17],
        )

    def test_comments_are_reported_and_edits_have_timestamps(self):
        raw = self.raw()
        raw["comments"] = [
            {
                "body": "<script>oops</script> needs #16 before merging.",
                "user": {"login": "reporter"},
                "html_url": "https://github.com/coopawhite/robot-loop/issues/21#issuecomment-1",
                "issue_url": "https://api.github.com/repos/coopawhite/robot-loop/issues/21",
                "created_at": "2026-12-05T01:00:00Z",
                "updated_at": "2026-12-05T01:30:00Z",
            }
        ]
        data = dashboard.build_data(raw, "2026-12-05T02:00:00Z")
        self.assertEqual(data["comments"][0]["author"], "reporter")
        self.assertEqual(data["comments"][0]["updated_at"], "2026-12-05T01:30:00Z")
        self.assertIn("<script>", data["comments"][0]["summary"])
        self.assertEqual(
            data["dependencies"][0]["kind"], "Reported dependency / integration note"
        )

    def test_closed_issue_not_verified_workstream(self):
        raw = self.raw()
        raw["issues"][0]["state"] = "closed"
        data = dashboard.build_data(raw, "2026-12-05T02:00:00Z")
        stream = next(s for s in data["roadmap"] if s["id"] == "perception")
        self.assertEqual(stream["state"], "Linked issues closed; verification unknown")

    def test_roadmap_includes_labelled_pr_without_issue_reference(self):
        raw = self.raw()
        raw["issues"] = []
        raw["pulls"] = [item(100)]
        raw["pulls"][0]["labels"] = [{"name": "stream:perception"}]
        data = dashboard.build_data(raw, "2026-12-05T02:00:00Z")
        stream = next(s for s in data["roadmap"] if s["id"] == "perception")
        self.assertEqual(stream["open_prs"], [100])
        self.assertEqual(stream["state"], "Open PRs remain; verification unknown")
        self.assertEqual(stream["assignees"], [])

    def test_roadmap_discovers_new_streams_and_deduplicates_connections(self):
        raw = self.raw()
        raw["issues"][0]["labels"] = [{"name": "stream:observability"}]
        raw["pulls"] = [item(100)]
        raw["pulls"][0]["labels"] = [{"name": "stream:observability"}]
        raw["pulls"][0]["body"] = "Refs #16"
        data = dashboard.build_data(raw, "2026-12-05T02:00:00Z")
        stream = next(s for s in data["roadmap"] if s["id"] == "observability")
        self.assertEqual(stream["open_issues"], [16])
        self.assertEqual(stream["prs"], [100])
        self.assertEqual(stream["open_prs"], [100])

    def test_roadmap_orders_open_gates_and_keeps_old_closed_evidence(self):
        raw = self.raw()
        raw["issues"] = [item(n) for n in range(100, 104)]
        for issue in raw["issues"]:
            issue["labels"] = [{"name": "stream:sim"}]
        raw["issues"][0]["assignees"] = [{"login": "assigned"}]
        raw["issues"][2].update(
            labels=[{"name": "stream:sim"}, {"name": "blocked"}],
            assignees=[{"login": "blocked-owner"}],
        )
        raw["issues"][3].update(state="closed", updated_at="2020-01-01T00:00:00Z")
        data = dashboard.build_data(raw, "2026-12-05T02:00:00Z")
        stream = next(s for s in data["roadmap"] if s["id"] == "sim")
        self.assertEqual(stream["open_issues"], [102, 101, 100])
        self.assertEqual([i["number"] for i in stream["closed_issues"]], [103])
        self.assertEqual(stream["closed_issues"][0]["title"], "Work")
        self.assertNotIn(103, [i["number"] for i in data["recent"]])

    def test_requested_person_is_not_assignee_or_accepted_owner(self):
        raw = self.raw()
        raw["issues"][0]["body"] = "@SamualAllan, please run this. mail@example.com"
        data = dashboard.build_data(raw, "2026-12-05T02:00:00Z")
        issue = data["issues"][0]
        self.assertEqual(issue["requested_mentions"], ["SamualAllan"])
        self.assertEqual(issue["assignees"], [])
        self.assertEqual(issue["inferred_owners"], [])

    def test_main_sha_uses_ref_metadata_without_file_contents(self):
        def api(endpoint, pages=False):
            if pages:
                return []
            if endpoint.endswith("/git/ref/heads/main"):
                return {"object": {"sha": "main-sha"}}
            self.fail(f"Unexpected content-bearing endpoint: {endpoint}")

        with patch.object(dashboard, "gh", side_effect=api):
            self.assertEqual(dashboard.fetch_sources()["main_sha"], "main-sha")

    def test_unlabelled_measurement_and_run_gates_stay_in_roadmap(self):
        raw = self.raw()
        raw["issues"] = [item(n) for n in (58, 59, 53, 54, 61)]
        data = dashboard.build_data(raw, "2026-12-05T02:00:00Z")
        streams = {s["id"]: s for s in data["roadmap"]}
        self.assertTrue({58, 59} <= set(streams["perception"]["open_issues"]))
        self.assertIn(53, streams["sim"]["open_issues"])
        self.assertTrue({54, 61} <= set(streams["learning"]["open_issues"]))
        self.assertTrue({58, 59} <= {b["number"] for b in data["blockers"]})

    def test_server_serves_only_dashboard_assets_without_caching(self):
        server = dashboard.ThreadingHTTPServer(
            ("127.0.0.1", 0),
            partial(dashboard.Handler, directory=str(dashboard.PUBLIC)),
        )
        thread = threading.Thread(target=server.serve_forever)
        thread.start()
        try:
            base = f"http://127.0.0.1:{server.server_port}"
            with urlopen(base + "/") as response:
                self.assertEqual(response.status, 200)
                self.assertEqual(response.headers["Cache-Control"], "no-store")
                self.assertIn(
                    "script-src 'self'", response.headers["Content-Security-Policy"]
                )
            for path in [
                "/.collect.lock",
                "/../dashboard.py",
                "/%2e%2e/dashboard.py",
                "/.opencode/todo.md",
            ]:
                with self.assertRaises(HTTPError) as error:
                    urlopen(base + path)
                self.assertEqual(error.exception.code, 404)
                error.exception.close()
        finally:
            server.shutdown()
            server.server_close()
            thread.join()

    def test_local_server_follows_fetched_snapshot_without_restart(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            remote, checkout = root / "remote", root / "checkout"

            def git(path, *args):
                return subprocess.run(
                    ["git", "-C", str(path), *args],
                    capture_output=True,
                    check=True,
                )

            remote.mkdir()
            git(remote, "init", "--initial-branch=dashboard-data")
            git(root, "clone", str(remote), str(checkout))
            server = dashboard.ThreadingHTTPServer(
                ("127.0.0.1", 0),
                partial(
                    dashboard.Handler,
                    directory=str(dashboard.PUBLIC),
                    repository=checkout,
                    snapshot_ref="refs/remotes/origin/dashboard-data",
                ),
            )
            thread = threading.Thread(target=server.serve_forever)
            thread.start()
            try:
                base = f"http://127.0.0.1:{server.server_port}"
                with urlopen(base) as response:
                    self.assertTrue(response.url.endswith("/?source=local"))
                with self.assertRaises(HTTPError) as error:
                    urlopen(base + "/data.json")
                self.assertEqual(error.exception.code, 503)
                error.exception.close()
                for health, stamp in [
                    ("ok", "2026-12-05T02:00:00Z"),
                    ("error", "2026-12-05T02:05:00Z"),
                ]:
                    snapshot = {
                        "health": health,
                        "last_attempt": stamp,
                        "last_success": "2026-12-05T02:00:00Z",
                        "data": {},
                        "error": "Collection failed" if health == "error" else None,
                    }
                    (remote / "data.json").write_text(json.dumps(snapshot))
                    git(remote, "add", "data.json")
                    git(
                        remote,
                        "-c",
                        "user.name=Test",
                        "-c",
                        "user.email=test@example.com",
                        "commit",
                        "-m",
                        "snapshot",
                    )
                    git(checkout, "fetch", "origin")
                    with urlopen(base + "/data.json") as response:
                        self.assertEqual(json.load(response), snapshot)
                        self.assertEqual(response.headers["Cache-Control"], "no-store")
                    with urlopen(
                        Request(base + "/data.json", method="HEAD")
                    ) as response:
                        self.assertEqual(response.read(), b"")
                        self.assertGreater(int(response.headers["Content-Length"]), 0)
                self.assertFalse((checkout / "data.json").exists())
                git(remote, "config", "uploadpack.allowFilter", "true")
                filtered = root / "filtered"
                git(
                    root,
                    "clone",
                    "--filter=blob:none",
                    "--no-checkout",
                    remote.as_uri(),
                    str(filtered),
                )
                server.RequestHandlerClass = partial(
                    dashboard.Handler,
                    directory=str(dashboard.PUBLIC),
                    repository=filtered,
                    snapshot_ref="refs/remotes/origin/dashboard-data",
                )
                with self.assertRaises(HTTPError) as error:
                    urlopen(base + "/data.json")
                self.assertEqual(error.exception.code, 503)
                error.exception.close()
                git(filtered, "show", "origin/dashboard-data:data.json")
                with urlopen(base + "/data.json") as response:
                    self.assertEqual(json.load(response), snapshot)
            finally:
                server.shutdown()
                server.server_close()
                thread.join()


if __name__ == "__main__":
    unittest.main()
