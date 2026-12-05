"""Real-Firefox dashboard checks with an isolated profile and temporary loopback server."""

import base64
import json
import os
import shutil
import signal
import socket
import subprocess
import tempfile
import threading
import time
from functools import partial
from pathlib import Path
from urllib.parse import urlsplit

from dashboard import PUBLIC, ROOT, Handler, ThreadingHTTPServer, build_data


class Marionette:
    def __init__(self, connection):
        self.connection = connection
        self.connection.settimeout(20)
        self.sequence = 0
        self.receive()

    def receive(self):
        size = bytearray()
        while (byte := self.connection.recv(1)) != b":":
            if not byte:
                raise RuntimeError("Browser connection closed")
            size.extend(byte)
        length = int(size)
        payload = bytearray()
        while len(payload) < length:
            chunk = self.connection.recv(length - len(payload))
            if not chunk:
                raise RuntimeError("Browser connection closed")
            payload.extend(chunk)
        return json.loads(payload)

    def call(self, name, parameters=None):
        self.sequence += 1
        payload = json.dumps([0, self.sequence, name, parameters or {}]).encode()
        self.connection.sendall(str(len(payload)).encode() + b":" + payload)
        response = self.receive()
        if response[2]:
            raise RuntimeError(response[2])
        return response[3]


def main():
    firefox = shutil.which("firefox")
    if not firefox:
        raise SystemExit("Firefox is required only for this optional browser check.")
    with socket.socket() as probe:
        probe.bind(("127.0.0.1", 0))
        marionette_port = probe.getsockname()[1]
    original = json.loads((PUBLIC / "data.json").read_text())
    served = {"snapshot": original, "status": 200}

    class TestHandler(Handler):
        def do_GET(self):
            if urlsplit(self.path).path == "/data.json":
                payload = json.dumps(served["snapshot"]).encode()
                self.send_response(served["status"])
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(payload)))
                self.end_headers()
                self.wfile.write(payload)
            else:
                super().do_GET()

    server = ThreadingHTTPServer(
        ("127.0.0.1", 0), partial(TestHandler, directory=str(PUBLIC))
    )
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    browser = None
    connection = None
    try:
        with tempfile.TemporaryDirectory(prefix=".browser-check-", dir=ROOT) as profile:
            Path(profile, "user.js").write_text(
                f'user_pref("marionette.port", {marionette_port});\n'
                'user_pref("browser.shell.checkDefaultBrowser", false);\n'
                'user_pref("datareporting.policy.dataSubmissionEnabled", false);\n'
                'user_pref("toolkit.telemetry.enabled", false);\n'
            )
            browser = subprocess.Popen(
                [
                    firefox,
                    "--headless",
                    "--no-remote",
                    "--profile",
                    profile,
                    "--marionette",
                ],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                start_new_session=True,
            )
            try:
                deadline = time.monotonic() + 30
                while time.monotonic() < deadline:
                    try:
                        connection = socket.create_connection(
                            ("127.0.0.1", marionette_port), timeout=1
                        )
                        break
                    except OSError:
                        time.sleep(0.2)
                if connection is None:
                    raise RuntimeError(
                        "Firefox Marionette did not start within 30 seconds"
                    )
                client = Marionette(connection)
                client.call("WebDriver:NewSession", {"capabilities": {}})
                client.call("WebDriver:SetWindowRect", {"width": 1440, "height": 1100})
                client.call(
                    "WebDriver:Navigate",
                    {"url": f"http://127.0.0.1:{server.server_port}/?source=local"},
                )
                ready = client.call(
                    "WebDriver:ExecuteAsyncScript",
                    {
                        "script": """
                    const done = arguments[arguments.length - 1];
                    const deadline = Date.now() + 10000;
                    function check() {
                      if (document.querySelectorAll('#metrics .metric').length) return done(true);
                      if (Date.now() > deadline) return done(false);
                      setTimeout(check, 100);
                    } check();
                    """,
                        "args": [],
                        "scriptTimeout": 12000,
                    },
                )
                if not ready.get("value"):
                    raise AssertionError("Dashboard did not render the snapshot")
                result = client.call(
                    "WebDriver:ExecuteScript",
                    {
                        "script": """
                    const assert = (ok, label) => { if (!ok) throw new Error(label); };
                    const payload = '<img src=x onerror="window.injected=true"><script>bad</script>';
                    const p = el('p', payload);
                    assert(p.textContent === payload && p.children.length === 0, 'safe text rendering');
                    for (const value of ['javascript:alert(1)', 'data:text/html,hi', 'http://github.com/x',
                      'https://github.com.evil.test/x', 'https://user:pass@github.com/x']) {
                      assert(safeURL(value) === null, 'unsafe URL rejected');
                    }
                    assert(link('safe', 'https://github.com/coopawhite/robot-loop').rel === 'noopener noreferrer', 'link isolation');
                    const data = arguments[0].data;
                    const issueCount = data.issues.length;
                    assert(document.querySelectorAll('#issue-list .card').length === issueCount, 'all open issues');
                    assert(document.querySelectorAll('#pr-list .card').length === data.pulls.length, 'all open PRs');
                    document.querySelector('#issue-filter').value = 'nonexistent-filter-zzzz';
                    filterIssues();
                    assert(document.querySelectorAll('#issue-list .card').length === 0, 'filter empty state');
                    document.querySelector('#issue-filter').value = ''; filterIssues();
                    assert(document.querySelectorAll('#roadmap-list .card').length === data.roadmap.length, 'all workstreams');
                    for (const stream of data.roadmap) {
                      const card = document.getElementById(`workstream-${stream.id}`);
                      for (const number of stream.open_issues) {
                        const issue = data.issues.find(i => i.number === number);
                        assert(card.textContent.includes(`#${number} · ${issue.title}`), 'open gate title');
                      }
                      for (const number of stream.open_prs || stream.prs) {
                        const pr = data.pulls.find(p => p.number === number);
                        if (pr) assert(card.textContent.includes(`#${number} · ${pr.title}`), 'open PR title');
                      }
                    }
                    const focus = document.querySelector('#roadmap-focus');
                    for (const value of ['open', 'blocked', 'unassigned']) {
                      focus.value = value; focus.dispatchEvent(new Event('change'));
                      const expected = data.roadmap.filter(stream => {
                        const issues = data.issues.filter(i => stream.open_issues.includes(i.number));
                        return value === 'open' ? issues.length || data.pulls.some(p => stream.prs.includes(p.number)) :
                          value === 'blocked' ? issues.some(i => i.labels.includes('blocked')) :
                          issues.some(i => !i.assignees.length);
                      }).length;
                      assert(document.querySelectorAll('#roadmap-list .card').length === expected, `roadmap ${value} filter`);
                    }
                    focus.value = 'all'; focus.dispatchEvent(new Event('change'));
                    const search = document.querySelector('#roadmap-filter');
                    search.value = 'nonexistent-filter-zzzz'; search.dispatchEvent(new Event('input'));
                    assert(document.querySelectorAll('#roadmap-list .card').length === 0, 'roadmap empty search');
                    search.value = '  Stack & seating  '; search.dispatchEvent(new Event('input'));
                    assert(document.querySelectorAll('#roadmap-list .card').length === 1, 'roadmap title search');
                    return {checks: 13, prs: data.pulls.length, issues: issueCount};
                    """,
                        "args": [original],
                    },
                )

                def refresh_status():
                    return client.call(
                        "WebDriver:ExecuteAsyncScript",
                        {
                            "script": """
                        const done = arguments[arguments.length - 1];
                        refresh().then(() => done({
                          health: document.querySelector('#health').className,
                          prs: document.querySelectorAll('#pr-list .card').length,
                          streams: document.querySelectorAll('#roadmap-list .card').length,
                          search: document.querySelector('#roadmap-filter').value
                        }));
                        """,
                            "args": [],
                            "scriptTimeout": 12000,
                        },
                    )["value"]

                served["snapshot"] = {
                    **original,
                    "last_success": "2000-01-01T00:00:00Z",
                }
                stale = refresh_status()
                assert stale["health"] == "warn", "Stale snapshot not indicated"
                assert (
                    stale["streams"] == 1 and stale["search"] == "  Stack & seating  "
                ), "Refresh lost roadmap filter"
                served["status"] = 503
                error = refresh_status()
                assert error["health"] == "error" and error["prs"] == len(
                    original["data"]["pulls"]
                ), "Fetch error lost last data"
                empty = build_data(
                    {
                        "issues": [],
                        "pulls": [],
                        "comments": [],
                        "review_comments": [],
                        "reviews": [],
                        "main_sha": "empty",
                    },
                    "2000-01-02T00:00:00Z",
                )
                served.update(
                    snapshot={
                        **original,
                        "last_success": empty["collected_at"],
                        "data": empty,
                    },
                    status=200,
                )
                assert refresh_status()["prs"] == 0, "Empty repository retained old PRs"
                client.call(
                    "WebDriver:ExecuteScript",
                    {
                        "script": """
                    document.querySelector('#roadmap-filter').value = '';
                    document.querySelector('#roadmap-focus').value = 'open';
                    filterRoadmap();
                    if (document.querySelectorAll('#roadmap-list .card').length !== 0) {
                      throw new Error('Empty repository has open workstreams');
                    }
                    document.querySelector('#roadmap-focus').value = 'all'; filterRoadmap();
                    """,
                        "args": [],
                    },
                )
                served.update(snapshot=original, status=200)
                refresh_status()
                result["value"]["checks"] += 5
                screenshot = client.call("WebDriver:TakeScreenshot", {"full": False})
                (ROOT / "dashboard-preview.png").write_bytes(
                    base64.b64decode(screenshot["value"])
                )
                client.call("WebDriver:SetWindowRect", {"width": 390, "height": 844})
                mobile = client.call(
                    "WebDriver:ExecuteScript",
                    {
                        "script": """
                    return {value: document.documentElement.scrollWidth <= window.innerWidth};
                    """,
                        "args": [],
                    },
                )
                if not mobile["value"]["value"]:
                    raise AssertionError("Mobile viewport overflows horizontally")
                print(
                    json.dumps(
                        {
                            "browser": "Firefox",
                            "desktop": result["value"],
                            "mobile_overflow": False,
                            "preview": "site/dashboard-preview.png",
                        }
                    )
                )
            finally:
                if connection:
                    connection.close()
                if browser:
                    try:
                        os.killpg(browser.pid, signal.SIGTERM)
                    except ProcessLookupError:
                        pass
                    try:
                        browser.wait(timeout=5)
                    except subprocess.TimeoutExpired:
                        os.killpg(browser.pid, signal.SIGKILL)
                        browser.wait()
    finally:
        server.shutdown()
        server.server_close()
        thread.join()


if __name__ == "__main__":
    main()
