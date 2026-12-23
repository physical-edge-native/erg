"""No prices in public text (Issue #189; pena-meta decision of 2026-12-09: public text gives no prices or amounts).

Pass criterion: no currency amount (a yen, dollar, pound or euro sign followed by a number, or a number followed by
JPY, USD, GBP or EUR) appears in the README, docs/ or hardware/. Prices are kept privately.
"""

import re
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
AMOUNT = re.compile(r"(?:[¥$£€]|US\$)\s?\d|\d[\d,.]*\s?(?:JPY|USD|GBP|EUR)\b")
TEXT = (".md", ".csv", ".txt", ".html")


def public_files():
    yield ROOT / "README.md"
    for top in ("docs", "hardware"):
        for p in sorted((ROOT / top).rglob("*")):
            if p.suffix in TEXT and p.is_file():
                yield p


def test_no_currency_amounts_in_public_text():
    found = []
    for p in public_files():
        for n, line in enumerate(p.read_text(encoding="utf-8").splitlines(), 1):
            if AMOUNT.search(line):
                found.append(f"{p.relative_to(ROOT)}:{n}: {line.strip()[:100]}")
    assert not found, "currency amounts in public text:\n" + "\n".join(found)
