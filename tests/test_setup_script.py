"""scripts/cloudflare/setup.sh against a fake curl and Wrangler, so nothing reaches Cloudflare."""

import os
import subprocess
from pathlib import Path

import pytest

SCRIPT = Path(__file__).parents[1] / "scripts/cloudflare/setup.sh"
CURL = """#!/usr/bin/env bash
out=/dev/null; method=GET; url=""
while [ $# -gt 0 ]; do
  case "$1" in
    -o) out=$2; shift ;;
    -X) method=$2; shift ;;
    -H|-w) shift ;;
    -*) ;;
    *) url=$1 ;;
  esac
  shift
done
echo "$method $url" >> "$LOG"
case "$method $url" in
  *"/config?"*) echo '{"overrides":{"prefix":"p"}}' ;;
  "DELETE "*) printf %s "$DELETE_STATUS" ;;
  *"/tables") echo '{"identifiers":[{"namespace":["robot"],"name":"episodes"}]}' > "$out"; printf 200 ;;
esac
"""


def run(tmp_path, args, delete_status="204"):
    bin_dir, log = tmp_path / "bin", tmp_path / "log"
    bin_dir.mkdir()
    (bin_dir / "curl").write_text(CURL)
    (bin_dir / "wrangler").write_text(
        '#!/usr/bin/env bash\necho "wrangler $*" >> "$LOG"\n'
    )
    for f in bin_dir.iterdir():
        f.chmod(0o755)
    env = {
        **os.environ,
        "PATH": f"{bin_dir}:{os.environ['PATH']}",
        "LOG": str(log),
        "DELETE_STATUS": delete_status,
        "WRANGLER": str(bin_dir / "wrangler"),
        **{
            k: "x"
            for k in (
                "R2_ACCOUNT_ID",
                "R2_ACCESS_KEY_ID",
                "R2_SECRET_ACCESS_KEY",
                "R2_BUCKET",
            )
        },
        "WRANGLER_BASIN_SQL_AUTH_TOKEN": "x",
    }
    done = subprocess.run(
        ["bash", str(SCRIPT), *args],
        env=env,
        capture_output=True,
        text=True,
        check=False,
    )
    return done.returncode, log.read_text()


@pytest.mark.parametrize(
    "args,delete_status,code,deletes,creates",
    [
        (["sinks"], "204", 1, False, False),
        (["streams"], "204", 1, False, False),
        (["all"], "204", 1, False, False),
        (["sinks", "--drop-tables"], "403", 1, True, False),
        (["sinks", "--drop-tables"], "500", 1, True, False),
        (["sinks", "--drop-tables"], "204", 0, True, True),
        (["sinks", "--drop-tables"], "404", 0, True, True),
    ],
)
def test_tables_are_dropped_only_when_asked_and_sinks_only_follow_a_drop(
    tmp_path, args, delete_status, code, deletes, creates
):
    returncode, log = run(tmp_path, args, delete_status)
    assert returncode == code
    assert ("DELETE " in log) == deletes
    assert ("sinks create" in log) == creates
    assert ("pipelines delete" in log) == deletes
