import io
import tarfile

import pytest

from robot_loop.adapters.local import Folder
from robot_loop.cmd import sync_sim, wiring


@pytest.mark.parametrize("available,expected", [(True, 0), (False, 1)])
def test_required_sync_reports_alloy_failure_after_r2_accepts(tmp_path, monkeypatch, capsys, available, expected):
    from tests.test_alloy import FILES

    archive = tmp_path / "bundles.tar.gz"
    with tarfile.open(archive, "w:gz") as tar:
        for key, body in FILES.items():
            info = tarfile.TarInfo(f"net_v4/telemetry/{key}")
            info.size = len(body)
            tar.addfile(info, io.BytesIO(body))
    delivered = []

    def send(files, name):
        if not available:
            raise OSError("offline")
        delivered.append(name)

    monkeypatch.setattr(wiring, "load_env", lambda: None)
    monkeypatch.setenv("ALLOY_API_KEY", "test-only")
    monkeypatch.setattr(wiring, "r2", lambda: Folder(tmp_path / "r2"))
    monkeypatch.setattr("robot_loop.adapters.alloy.upload_recording", send)
    monkeypatch.setattr(sync_sim, "download", lambda run_id, folder: archive)
    monkeypatch.setattr("sys.argv", [
        "sync_sim", "run", "--require-alloy",
        "--out", str(tmp_path / "download"), "--runs", str(tmp_path / "rows"),
    ])
    assert sync_sim.main() == expected
    assert len(Folder(tmp_path / "r2").keys("raw", "manifest.json")) == 1
    assert delivered == (["abc"] if available else [])
    assert f"{expected} failed" in capsys.readouterr().out
