"""Write models/quadruped.urdf from models/quadruped.xml (Issue #52).

Usage: uv run python scripts/make_urdf.py [--check]
With --check, exit with status 1 if the committed URDF differs from what this script writes.
"""

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from erg import urdf  # noqa: E402


def main() -> None:
    text = urdf.urdf()
    if "--check" in sys.argv:
        sys.exit(0 if urdf.URDF_PATH.read_text() == text else 1)
    urdf.URDF_PATH.write_text(text)


if __name__ == "__main__":
    main()
