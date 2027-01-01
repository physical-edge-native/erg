"""scripts/torque_peak.py (Issue #252) runs and finds the peak in a knee."""

import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent


def test_where_names_the_worst_joint():
    out = subprocess.run([sys.executable, str(ROOT / "scripts" / "torque_peak.py"), "where"], cwd=ROOT, check=True,
                         capture_output=True, text=True).stdout
    assert "worst: H" in out and "knee" in out.split("worst:")[1].split(";")[0]
