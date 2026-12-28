"""Architecture guardrails enforcing minimal dependencies and layer boundaries."""

from __future__ import annotations

import ast
from pathlib import Path

SRC_DIR = Path(__file__).resolve().parents[1] / "src" / "inverted_pendulum_pid"

FORBIDDEN_HEAVY_DEPS = {"numpy", "scipy", "mujoco", "gymnasium", "pandas"}
CORE_MODULES = ("physics.py", "pid.py", "simulator.py", "explanations.py")


def _imported_roots(file_path: Path) -> set[str]:
    """Return top-level module names imported inside ``file_path``."""
    tree = ast.parse(file_path.read_text(encoding="utf-8"), filename=str(file_path))
    roots: set[str] = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            for alias in node.names:
                roots.add(alias.name.split(".")[0])
        elif isinstance(node, ast.ImportFrom) and node.module is not None:
            roots.add(node.module.split(".")[0])
    return roots


def test_no_heavy_scientific_dependencies_anywhere() -> None:
    for py_file in SRC_DIR.glob("*.py"):
        imports = _imported_roots(py_file)
        forbidden = imports & FORBIDDEN_HEAVY_DEPS
        assert not forbidden, f"{py_file.name} imports forbidden deps: {forbidden}"


def test_core_modules_do_not_import_ui_or_chart_libs() -> None:
    ui_libs = {"streamlit", "plotly"}
    for module_name in CORE_MODULES:
        imports = _imported_roots(SRC_DIR / module_name)
        leaked = imports & ui_libs
        assert not leaked, f"{module_name} must not import UI libs: {leaked}"
