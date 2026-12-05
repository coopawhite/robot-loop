"""Offline Firefox checks for robot rendering, kinematics and telemetry state changes."""

import base64
import json
import os
import shutil
import socket
import subprocess
import tempfile
import threading
import time
from functools import partial
from pathlib import Path
from urllib.parse import urlsplit

from dashboard import PUBLIC, Handler, ThreadingHTTPServer, build_data
from dashboard_browser_check import Marionette

ROOT = Path(__file__).resolve().parents[1]


def main():
    firefox = shutil.which("firefox")
    if not firefox:
        raise SystemExit("Firefox is required.")
    served = {"sample": None, "status": 200}
    raw = {
        "issues": [],
        "pulls": [],
        "comments": [],
        "review_comments": [],
        "reviews": [],
        "main_sha": "offline-check",
    }
    snapshot = {
        "health": "ok",
        "last_success": "2026-12-05T05:00:00Z",
        "last_attempt": "2026-12-05T05:00:00Z",
        "error": None,
        "data": build_data(raw, "2026-12-05T05:00:00Z"),
    }

    class TestHandler(Handler):
        def log_message(self, *_args):
            pass

        def do_GET(self):
            path = urlsplit(self.path).path
            if path == "/api/robot-state":
                body = served["sample"]
                status = served["status"] if body is not None else 204
            elif path == "/data.json":
                body, status = snapshot, 200
            else:
                return super().do_GET()
            payload = json.dumps(body).encode() if status != 204 else b""
            self.send_response(status)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(payload)))
            self.end_headers()
            self.wfile.write(payload)

    server = ThreadingHTTPServer(
        ("127.0.0.1", 0), partial(TestHandler, directory=str(PUBLIC))
    )
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    with socket.socket() as probe:
        probe.bind(("127.0.0.1", 0))
        port = probe.getsockname()[1]
    browser = None
    connection = None
    try:
        with tempfile.TemporaryDirectory(
            prefix="robot-browser-", dir="/tmp/opencode"
        ) as profile:
            Path(profile, "user.js").write_text(
                f'user_pref("marionette.port", {port});\n'
                'user_pref("browser.shell.checkDefaultBrowser", false);\n'
                'user_pref("datareporting.policy.dataSubmissionEnabled", false);\n'
                'user_pref("webgl.force-enabled", true);\n'
            )
            browser = subprocess.Popen(
                [firefox, "--no-remote", "--profile", profile, "--marionette"]
                + ([] if os.environ.get("DISPLAY") else ["--headless"]),
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )
            deadline = time.monotonic() + 30
            while time.monotonic() < deadline:
                try:
                    connection = socket.create_connection(
                        ("127.0.0.1", port), timeout=1
                    )
                    break
                except OSError:
                    time.sleep(0.2)
            if connection is None:
                raise RuntimeError("Firefox did not start")
            client = Marionette(connection)
            client.call("WebDriver:NewSession", {"capabilities": {}})
            client.call("WebDriver:SetWindowRect", {"width": 1440, "height": 1100})
            client.call(
                "WebDriver:Navigate",
                {
                    "url": f"http://127.0.0.1:{server.server_port}/?source=local#live-robot"
                },
            )

            def script(code, args=None):
                return client.call(
                    "WebDriver:ExecuteScript", {"script": code, "args": args or []}
                ).get("value")

            def wait(expression):
                result = client.call(
                    "WebDriver:ExecuteAsyncScript",
                    {
                        "script": f"""
                    const done = arguments[arguments.length - 1];
                    const deadline = Date.now() + 15000;
                    function check() {{
                      if ({expression}) return done(true);
                      if (Date.now() > deadline) return done(false);
                      setTimeout(check, 100);
                    }} check();
                    """,
                        "args": [],
                        "scriptTimeout": 17000,
                    },
                ).get("value")
                if not result:
                    raise AssertionError(
                        f"Timed out: {expression}; "
                        + str(
                            script(
                                "return document.getElementById('robot-note').textContent"
                            )
                        )
                    )

            wait("document.getElementById('robot-viewport').dataset.ready")
            assert (
                script("return document.getElementById('robot-viewport').dataset.ready")
                == "true"
            ), (
                "WebGL must render for this check; run under Xvfb if headless WebGL is unavailable."
            )
            wait("document.getElementById('robot-status').dataset.state === 'waiting'")
            assert (
                script("return document.getElementById('robot-j1').textContent") == "—"
            )
            script("document.getElementById('robot-preview').click()")
            wait("document.getElementById('robot-status').dataset.state === 'preview'")
            wait("document.getElementById('robot-j2').textContent !== '—'")
            script("document.getElementById('robot-preview').click()")
            wait("document.getElementById('robot-status').dataset.state === 'waiting'")
            wait("document.getElementById('robot-j1').textContent === '—'")

            def pose(age=0, joint=25):
                return {
                    "version": 1,
                    "source": "robot",
                    "captured_at": script(
                        "return new Date(Date.now() - arguments[0]).toISOString()",
                        [age],
                    ),
                    "joints_deg": [joint, 30, -40, 0, -70, 0],
                }

            served["sample"] = pose()
            wait("document.getElementById('robot-status').dataset.state === 'live'")
            wait("document.getElementById('robot-j1').textContent === '25.0°'")
            served["sample"] = pose(joint=40)
            wait("document.getElementById('robot-j1').textContent === '40.0°'")
            served["status"] = 503
            wait("document.getElementById('robot-status').dataset.state === 'offline'")
            assert (
                script("return document.getElementById('robot-j1').textContent")
                == "40.0°"
            )
            served["status"] = 200
            served["sample"] = pose(joint=55)
            wait("document.getElementById('robot-j1').textContent === '55.0°'")
            served["sample"] = {**pose(), "joints_deg": [1, 2]}
            wait(
                "document.getElementById('robot-note').textContent.includes('Invalid telemetry')"
            )
            assert (
                script("return document.getElementById('robot-j1').textContent")
                == "55.0°"
            )
            served["sample"] = pose(10000, joint=70)
            wait(
                "document.getElementById('robot-note').textContent.includes('Out-of-order')"
            )
            served["sample"] = pose(-10000, joint=70)
            wait("document.getElementById('robot-note').textContent.includes('clock')")
            served["sample"] = pose(joint=60)
            wait("document.getElementById('robot-j1').textContent === '60.0°'")
            wait("document.getElementById('robot-status').dataset.state === 'stale'")
            assert (
                script("return document.getElementById('robot-overlay').textContent")
                == "LAST MEASURED POSE"
            )
            script("document.getElementById('robot-preview').click()")
            wait("document.getElementById('robot-status').dataset.state === 'preview'")
            script("document.getElementById('robot-preview').click()")
            wait("document.getElementById('robot-j1').textContent === '60.0°'")

            solutions = json.loads(
                (
                    ROOT / "vendor/lr_mate_starter/event_2026-12-05/cell/fk_check.json"
                ).read_text()
            )["solutions"]
            result = client.call(
                "WebDriver:ExecuteAsyncScript",
                {
                    "script": """
                const solutions = arguments[0], done = arguments[arguments.length - 1];
                import('/robot/model.js').then(async ({loadModel}) => {
                  const model = await loadModel(new URL('/robot/model/cell.urdf', location.href));
                  for (const solution of solutions) {
                    const q = [...solution.q_urdf_deg];
                    q[2] -= q[1];
                    model.setJoints(q);
                    const p = model.cupPosition();
                    const actual = [p.x, p.y, p.z];
                    if (Math.hypot(...actual.map((x, i) => x - solution.cup_tip_fk_mm[i])) > 0.01)
                      throw new Error('Cup FK differs from independent recorded solution');
                  }
                  done({ok: true, count: solutions.length});
                }).catch(error => done({error: error.message}));
                """,
                    "args": [solutions],
                    "scriptTimeout": 15000,
                },
            ).get("value")
            assert result.get("ok"), result
            script(
                "document.getElementById('robot-preview').click(); document.getElementById('live-robot').scrollIntoView()"
            )
            wait("document.getElementById('robot-status').dataset.state === 'preview'")
            screenshot = client.call("WebDriver:TakeScreenshot", {"full": False})[
                "value"
            ]
            Path("/tmp/opencode/robot-panel.png").write_bytes(
                base64.b64decode(screenshot)
            )
            client.call("WebDriver:SetWindowRect", {"width": 390, "height": 844})
            wait("document.documentElement.scrollWidth <= innerWidth")
            print(
                f"Robot panel: WebGL, preview/live/stale/failure/recovery/order/clock, {result['count']} FK poses, mobile: PASS"
            )
            client.call("Marionette:Quit", {"flags": ["eForceQuit"]})
    finally:
        if connection:
            connection.close()
        if browser:
            try:
                browser.wait(timeout=5)
            except subprocess.TimeoutExpired:
                browser.terminate()
                browser.wait(timeout=5)
        server.shutdown()
        server.server_close()
        thread.join()


if __name__ == "__main__":
    main()
