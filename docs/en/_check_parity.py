#!/usr/bin/env python3
"""Check structural parity between docs/en Markdown files and Japanese sources."""

from __future__ import annotations

import re
import sys
from dataclasses import dataclass
from pathlib import Path


EN_DIR = Path(__file__).resolve().parent
DOCS_DIR = EN_DIR.parent
MIN_LINE_RATIO = 0.75

HEADING_RE = re.compile(r"^#{1,6}\s+")
TABLE_ROW_RE = re.compile(r"^\s*\|.*\|\s*$")
LIST_ITEM_RE = re.compile(r"^\s*(?:[-+*]|\d+[.)])\s+")
FENCE_RE = re.compile(r"^\s*```")


@dataclass(frozen=True)
class Metrics:
    headings: int
    table_rows: int
    list_items: int
    code_blocks: int
    lines: int


def measure(path: Path) -> Metrics:
    lines = path.read_text(encoding="utf-8").splitlines()
    headings = table_rows = list_items = code_blocks = 0
    in_code_block = False

    for line in lines:
        if FENCE_RE.match(line):
            if not in_code_block:
                code_blocks += 1
            in_code_block = not in_code_block
            continue
        if in_code_block:
            continue
        headings += bool(HEADING_RE.match(line))
        table_rows += bool(TABLE_ROW_RE.match(line))
        list_items += bool(LIST_ITEM_RE.match(line))

    return Metrics(headings, table_rows, list_items, code_blocks, len(lines))


def main() -> int:
    translations = sorted(EN_DIR.glob("*.md"))
    failures: list[str] = []

    if not translations:
        print("FAIL: no Markdown translations found in docs/en")
        return 1

    fields = (
        ("headings", "heading count"),
        ("table_rows", "table row count"),
        ("list_items", "list item count"),
        ("code_blocks", "code block count"),
    )

    for translation in translations:
        source = DOCS_DIR / translation.name
        if not source.is_file():
            failures.append(f"{translation.name}: source file not found: {source}")
            continue

        expected = measure(source)
        actual = measure(translation)
        file_failures: list[str] = []

        for field, label in fields:
            expected_value = getattr(expected, field)
            actual_value = getattr(actual, field)
            if expected_value != actual_value:
                file_failures.append(
                    f"{label}: expected {expected_value}, actual {actual_value}"
                )

        ratio = actual.lines / expected.lines if expected.lines else 1.0
        if ratio < MIN_LINE_RATIO:
            file_failures.append(
                f"line ratio: expected >= {MIN_LINE_RATIO:.0%}, actual {ratio:.1%} "
                f"({actual.lines}/{expected.lines})"
            )

        if file_failures:
            failures.extend(f"{translation.name}: {item}" for item in file_failures)
        else:
            print(
                f"PASS {translation.name}: headings={actual.headings}, "
                f"table_rows={actual.table_rows}, list_items={actual.list_items}, "
                f"code_blocks={actual.code_blocks}, lines={actual.lines}/{expected.lines} "
                f"({ratio:.1%})"
            )

    if failures:
        for failure in failures:
            print(f"FAIL {failure}")
        return 1

    print(f"PASS: checked {len(translations)} translation file(s)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
