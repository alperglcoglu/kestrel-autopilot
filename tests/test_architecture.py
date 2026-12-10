"""The flight controller must not depend on the simulator (the future MCU boundary)."""

import ast
from pathlib import Path

import kestrel.fc

FC_DIR = Path(kestrel.fc.__file__).parent


def imported_modules(path: Path):
    tree = ast.parse(path.read_text(encoding="utf-8"))
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            yield from (a.name for a in node.names)
        elif isinstance(node, ast.ImportFrom) and node.module:
            yield node.module


def test_fc_does_not_import_sim():
    offenders = [
        f"{py.name}: {mod}"
        for py in sorted(FC_DIR.rglob("*.py"))
        for mod in imported_modules(py)
        if mod == "kestrel.sim" or mod.startswith("kestrel.sim.")
        or mod.startswith(("kestrel.simulate", "kestrel.scenarios", "kestrel.tools"))
    ]
    assert offenders == []


def test_student_code_does_not_import_the_simulator():
    import kestrel.student
    student = Path(kestrel.student.__file__).parent
    offenders = [
        f"{py.name}: {mod}"
        for py in sorted(student.rglob("*.py"))
        for mod in imported_modules(py)
        if mod.startswith(("kestrel.sim", "kestrel.lab", "kestrel.scenarios", "kestrel.tools"))
    ]
    assert offenders == []
