"""Writes this checkout's antioch.yaml from antioch.example.yaml with a unique project id."""

from pathlib import Path
from uuid import uuid4

ROOT = Path(__file__).resolve().parents[1]


def main():
    target = ROOT / "antioch.yaml"
    if target.exists():
        print(f"Keeping {target}")
        return
    template = (ROOT / "antioch.example.yaml").read_text()
    target.write_text(template.replace("REPLACE-WITH-UNIQUE-ID", uuid4().hex))
    print(f"Created {target}")


if __name__ == "__main__":
    main()
