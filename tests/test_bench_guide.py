"""The operator's guide for the servo bench run (Issue #217, docs/design/2026-11-27-servo-model.md) names only
commands and options that scripts/servo_bench.py has.

Pass criterion: every `servo_bench.py <command> ... --option` in the guide is a command of the script, and each
long option it uses with that command is accepted by that command's parser.

Written with an AI assistant.
"""

import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
GUIDE = ROOT / "docs" / "design" / "2026-11-27-servo-model.md"
SCRIPT = ROOT / "scripts" / "servo_bench.py"


def _help(*args) -> str:
    r = subprocess.run([sys.executable, str(SCRIPT), *args, "--help"], capture_output=True, text=True)
    assert r.returncode == 0, r.stderr
    return r.stdout


def test_guide_commands_exist():
    text = GUIDE.read_text(encoding="utf-8")
    guide = text[text.index("### Operator's guide"):]
    uses = re.findall(r"servo_bench\.py (\w[\w-]*)([^`]*)`", guide)
    assert {c for c, _ in uses} >= {"run", "fit", "validate"}
    for command, rest in uses:
        h = _help(command)
        for opt in re.findall(r"(--[a-z][\w-]*)", rest):
            assert opt in h, f"{command} has no option {opt}"
