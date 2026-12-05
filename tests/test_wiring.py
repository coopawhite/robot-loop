import os
import subprocess

import pytest

from robot_loop.cmd.wiring import SECRETS, load_env


@pytest.mark.parametrize(
    "preset,file_text,fnox_values,gets",
    [
        (
            {"R2_BUCKET": "already"},
            "R2_BUCKET=from-file\n# comment\nR2_ACCOUNT_ID=acct\n",
            {},
            [
                "R2_ACCESS_KEY_ID",
                "R2_SECRET_ACCESS_KEY",
                "WRANGLER_BASIN_SQL_AUTH_TOKEN",
                "ALLOY_API_KEY",
                "VLA_API_KEY",
                "VLA_MODEL",
                "VLA_BASE_URL",
            ],
        ),
        (
            {},
            "",
            {key: f"fnox-{key}" for key in SECRETS},
            list(SECRETS),
        ),
        (
            {key: "set" for key in SECRETS},
            "R2_BUCKET=from-file\n",
            {},
            [],
        ),
    ],
)
def test_load_env_fills_gaps_from_a_file_then_fnox(
    monkeypatch, tmp_path, preset, file_text, fnox_values, gets
):
    for key in SECRETS:
        monkeypatch.delenv(key, raising=False)
    for key, value in preset.items():
        monkeypatch.setenv(key, value)
    path = tmp_path / ".env"
    path.write_text(file_text)
    asked = []

    def which(name):
        return "/usr/bin/fnox" if name == "fnox" else None

    def run(args, **kwargs):
        asked.append(args[-1])
        if args[-1] not in fnox_values:
            raise subprocess.CalledProcessError(1, args)
        return subprocess.CompletedProcess(args, 0, stdout=fnox_values[args[-1]] + "\n")

    monkeypatch.setattr("robot_loop.cmd.wiring.shutil.which", which)
    monkeypatch.setattr("robot_loop.cmd.wiring.subprocess.run", run)
    load_env(path)

    assert asked == gets
    expect = dict(preset)
    for line in file_text.splitlines():
        if line and not line.startswith("#") and "=" in line:
            key, value = line.split("=", 1)
            expect.setdefault(key, value)
    for key, value in fnox_values.items():
        expect.setdefault(key, value)
    for key, value in expect.items():
        assert os.environ.get(key) == value
