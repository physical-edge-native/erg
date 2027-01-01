"""The check-list on the per-leg policy's failure (Issue #224) answers every one of its 32 items."""

import re
from pathlib import Path

DOC = Path(__file__).resolve().parent.parent / "docs" / "research" / "2027-01-01-walking-checklist.md"


def test_all_32_items_are_answered():
    text = DOC.read_text(encoding="utf-8")
    items = [int(n) for n in re.findall(r"^\*\*(\d+)\. ", text, re.M)]
    assert items == list(range(1, 33))
    # every item has an answer for gauss's runs (G) and for erg's set-up (E)
    parts = re.split(r"^\*\*\d+\. ", text, flags=re.M)[1:]
    for n, part in enumerate(parts, 1):
        body = part.split("\n## ")[0]
        assert re.search(r"^- G\b", body, re.M), n
        assert re.search(r"^- (G and )?E\b|\bE: ", body, re.M), n
