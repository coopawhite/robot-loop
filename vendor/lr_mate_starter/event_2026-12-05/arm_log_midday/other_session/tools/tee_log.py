"""Show piped output live and append it to a log file (Windows cmd has no tee).

Usage:  some_command 2>&1 | python tools\\tee_log.py runs\\log.txt
Run the producing command with `python -u` so lines appear as they are printed.
"""
from __future__ import annotations

import sys


def main(argv=None) -> int:
    argv = sys.argv[1:] if argv is None else argv
    if len(argv) != 1:
        print("usage: <command> 2>&1 | python tools\\tee_log.py <logfile>")
        return 2
    with open(argv[0], "a", encoding="utf-8", errors="replace") as log:
        for line in sys.stdin:
            sys.stdout.write(line)
            sys.stdout.flush()
            log.write(line)
            log.flush()
    return 0


if __name__ == "__main__":
    sys.exit(main())
