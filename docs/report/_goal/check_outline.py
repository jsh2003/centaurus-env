#!/usr/bin/env python3
"""Structural checker for docs/report/final_report_outline.md.

Checks that every required section exists and contains the mandatory blocks,
minimum bullet counts and source tags defined in docs/report/_goal/OUTLINE_BRIEF.md.
It does not judge content quality. Prints one line per failure and ends with
'OUTLINE CHECK: PASS' (exit 0) or 'OUTLINE CHECK: FAIL (<n> problems)' (exit 1).
"""
import re
import sys

FULL_BLOCKS = [
    "Purpose",
    "Must contain",
    "Key facts with source",
    "Figures and tables",
    "Covers",
    "[OPEN] data still needed",
    "Writing notes",
]
APPENDIX_BLOCKS = ["Purpose", "Must contain", "Key facts with source"]

SECTIONS = (
    ["Executive Summary", "Glossary"]
    + [f"4.{i}" for i in range(1, 7)]
    + [f"6.{i}" for i in range(1, 6)]
    + [f"7.{i}" for i in range(1, 8)]
    + [f"8.{i}" for i in range(1, 4)]
    + [f"9.{i}" for i in range(1, 6)]
    + [f"10.{i}" for i in range(1, 5)]
    + [f"11.{i}" for i in range(1, 3)]
    + [f"12.{i}" for i in range(1, 6)]
    + [f"13.{i}" for i in range(1, 3)]
    + [f"14.{i}" for i in range(1, 4)]
)
APPENDICES = [f"Appendix {c}" for c in "ABCDEFGHIJKLMNOP"]
REVIEW_CHAPTERS = ["1", "2", "3", "5"]
OWNERS = ["Lartey", "Hof", "Gielen", "Rico"]

HEADING = re.compile(r"^(#{1,6})\s+(.*?)\s*$")
LABEL = re.compile(r"^\*\*(.+?)\*\*\s*$")
BULLET = re.compile(r"^\s*[-*]\s+\S")


def parse(lines):
    """Return list of (title, body_lines) for every heading."""
    sections, title, body = [], None, []
    for line in lines:
        m = HEADING.match(line)
        if m:
            if title is not None:
                sections.append((title, body))
            title, body = m.group(2), []
        elif title is not None:
            body.append(line)
    if title is not None:
        sections.append((title, body))
    return sections


def find(sections, key):
    pattern = re.compile(r"^" + re.escape(key) + r"(\s|$|[–\-:.])")
    return [b for t, b in sections if pattern.match(t)]


def blocks(body):
    """Map label -> list of bullet lines."""
    out, current = {}, None
    for line in body:
        m = LABEL.match(line.strip())
        if m:
            current = m.group(1).strip()
            out.setdefault(current, [])
        elif current and BULLET.match(line):
            out[current].append(line.strip())
    return out


def main(path):
    with open(path, encoding="utf-8") as f:
        sections = parse(f.read().splitlines())
    problems = []

    def check(key, required, min_must):
        hits = find(sections, key)
        if len(hits) != 1:
            problems.append(f"{key}: found {len(hits)} headings, expected 1")
            return
        b = blocks(hits[0])
        for label in required:
            if label not in b:
                problems.append(f"{key}: missing block **{label}**")
            elif not b[label]:
                problems.append(f"{key}: block **{label}** has no bullets")
        must = b.get("Must contain", [])
        if len(must) < min_must:
            problems.append(f"{key}: **Must contain** has {len(must)} bullets, need {min_must}")
        for bullet in b.get("Key facts with source", []):
            if "src:" not in bullet:
                problems.append(f"{key}: key fact without 'src:': {bullet[:70]}")

    for key in SECTIONS:
        check(key, FULL_BLOCKS, 25 if key == "Glossary" else 5)
    for key in APPENDICES:
        check(key, APPENDIX_BLOCKS, 2)

    for ch in REVIEW_CHAPTERS:
        hits = [b for t, b in sections
                if re.match(rf"^Review notes\s*[–\-]\s*Chapter {ch}\s*$", t)]
        if len(hits) != 1:
            problems.append(f"Review notes – Chapter {ch}: found {len(hits)}, expected 1")
        elif sum(1 for l in hits[0] if BULLET.match(l)) < 3:
            problems.append(f"Review notes – Chapter {ch}: fewer than 3 bullets")

    if not find(sections, "Open items by owner"):
        problems.append("missing '## Open items by owner'")
    for owner in OWNERS:
        if not [t for t, _ in sections if t.strip() == owner]:
            problems.append(f"Open items by owner: missing '### {owner}'")
    if not find(sections, "Proposed Decision Log entries"):
        problems.append("missing '## Proposed Decision Log entries'")

    open_count = sum(
        1 for _, body in sections for l in body if "[OPEN]" in l and BULLET.match(l)
    )
    for p in problems:
        print("FAIL:", p)
    print(f"Sections checked: {len(SECTIONS) + len(APPENDICES)}; [OPEN] bullets: {open_count}")
    if problems:
        print(f"OUTLINE CHECK: FAIL ({len(problems)} problems)")
        return 1
    print("OUTLINE CHECK: PASS")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1] if len(sys.argv) > 1 else "docs/report/final_report_outline.md"))
