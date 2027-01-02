"""The assembly procedure of body L1 (Issue #115): docs/assembly/2026-11-29-body-l1.md.

Pass criteria:
- the procedure has the eight stages asked for in the issue, in order, and the three lists at the end;
- its buy list (List A, part 1) has exactly the rows of hardware/bom.csv (stage, part, role, quantity, spare), so
  the list the maintainer reads before the order cannot drift from the parts list.
"""

import csv
import re
from collections import Counter
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
PROCEDURE = ROOT / "docs" / "assembly" / "2026-11-29-body-l1.md"
BOM = ROOT / "hardware" / "bom.csv"

STAGES = (
    "1. Before parts arrive",
    "2. Servo setup",
    "3. Servo bench identification",
    "4. One leg",
    "5. Electronics per leg",
    "6. Torso and the four legs",
    "7. Firmware",
    "8. First power-on and checks",
)


def test_procedure_has_the_stages_and_lists_in_order():
    headings = [line[3:] for line in PROCEDURE.read_text(encoding="utf-8").splitlines() if line.startswith("## ")]
    found = [h for h in headings if any(h.startswith(s) for s in STAGES)]
    assert [next(s for s in STAGES if h.startswith(s)) for h in found] == list(STAGES)
    for name in ("List A: everything to buy", "List B:", "List C: remaining soldering"):
        assert any(h.startswith(name) for h in headings), name


def _buy_list_rows():
    text = PROCEDURE.read_text(encoding="utf-8")
    section = text.split("### Part 1:", 1)[1].split("### Part 2:", 1)[0]
    rows = []
    for line in section.splitlines():
        cells = [c.strip() for c in line.strip().strip("|").split("|")]
        if len(cells) == 7 and re.fullmatch(r"1|2|option", cells[0]):
            rows.append((cells[0], cells[1], cells[2], cells[3], cells[4]))
    return rows


def test_buy_list_matches_the_parts_list():
    with open(BOM, newline="", encoding="utf-8") as f:
        bom = [(r["stage"], r["part"].replace("|", "/"), r["role"], r["quantity"], r["spare"])
               for r in csv.DictReader(f)]
    assert Counter(_buy_list_rows()) == Counter(bom)
