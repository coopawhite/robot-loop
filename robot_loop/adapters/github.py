"""GitHub through git and the gh CLI: a draft pull request from files on a fresh branch, and issue comments."""

import re
import subprocess
import tempfile
from pathlib import Path


def _run(*args, cwd=None) -> str:
    return subprocess.run(args, check=True, capture_output=True, text=True, cwd=cwd).stdout.strip()


def main_versions(folder: str) -> set[int]:
    """The policy versions in folder on a freshly fetched origin/main."""
    _run("git", "fetch", "-q", "origin", "main")
    names = _run("git", "ls-tree", "--name-only", f"origin/main:{folder}").splitlines()
    return {int(m[1]) for n in names if (m := re.fullmatch(r"v(\d+)\.[a-z]+", n))}


def draft_pr(branch: str, files: dict[str, str], message: str, title: str, body: str, label: str) -> str:
    """Commits new files on a new branch from origin/main in a throwaway worktree, pushes it and opens a draft; returns its URL."""
    _run("git", "fetch", "-q", "origin", "main")
    with tempfile.TemporaryDirectory() as tmp:
        tree = Path(tmp) / "tree"
        _run("git", "worktree", "add", "-q", "-b", branch, str(tree), "origin/main")
        try:
            if taken := [p for p in files if (tree / p).exists()]:
                raise FileExistsError(f"already on origin/main: {', '.join(taken)}")
            for path, text in files.items():
                (tree / path).parent.mkdir(parents=True, exist_ok=True)
                (tree / path).write_text(text)
            _run("git", "add", *files, cwd=tree)
            _run("git", "commit", "-q", "-m", message, cwd=tree)
            _run("git", "push", "-q", "-u", "origin", branch, cwd=tree)
            return _run(
                "gh", "pr", "create", "--draft", "--base", "main", "--head", branch,
                "--title", title, "--body", body, "--label", label, cwd=tree,
            )
        finally:
            _run("git", "worktree", "remove", "--force", str(tree))


def comment(issue: int, body: str) -> str:
    return _run("gh", "issue", "comment", str(issue), "--body", body)
