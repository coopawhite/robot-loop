import ast
from pathlib import Path

import pytest

PACKAGE = Path(__file__).resolve().parents[1] / "robot_loop"
MAY_IMPORT = {
    "domain": {"domain"},
    "ports": {"domain"},
    "application": {"application", "domain", "ports"},
    "adapters": {"adapters", "domain", "ports"},
}
OUTSIDE_WORLD = {
    "os",
    "pathlib",
    "socket",
    "urllib",
    "subprocess",
    "shutil",
    "tarfile",
    "boto3",
    "cv2",
    "PIL",
    "numpy",
    "mujoco",
    "antioch",
    "isaacsim",
    "omni",
    "pxr",
    "robot_client",
    "alloy",
}
PURE = {"domain", "ports", "application"}
FILES = [
    p
    for p in sorted(PACKAGE.rglob("*.py"))
    if p.relative_to(PACKAGE).parts[0].removesuffix(".py") in MAY_IMPORT
]


def imports(path: Path) -> set[str]:
    names = set()
    for node in ast.walk(ast.parse(path.read_text())):
        if isinstance(node, ast.Import):
            names |= {a.name for a in node.names}
        elif isinstance(node, ast.ImportFrom) and node.module:
            names.add(node.module)
    return names


@pytest.mark.parametrize("path", FILES, ids=lambda p: str(p.relative_to(PACKAGE)))
def test_each_layer_imports_only_the_layers_beneath_it(path):
    layer = path.relative_to(PACKAGE).parts[0].removesuffix(".py")
    names = imports(path)
    layers = {n.split(".")[1] for n in names if n.startswith("robot_loop.")}
    assert layers <= MAY_IMPORT[layer]
    if layer in PURE:
        assert not {n.split(".")[0] for n in names} & OUTSIDE_WORLD
