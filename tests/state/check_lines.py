#!/usr/bin/env python3
"""The lines of F in a specification and in its test are the same.

Usage: check_lines.py <directory of the specifications> <directory of the tests>
"""
# SPDX-License-Identifier: MIT

from pathlib import Path
import re
import sys


def main():
    docs, tests = map(Path, sys.argv[1:3])
    if not docs.is_dir():
        print("Skipping: the specifications are not in this tree.")
        return 77
    errors = 0
    for test in sorted(tests.glob("*.c")):
        text = test.read_text(encoding="utf-8")
        listed = set(re.findall(r"\bX\((\w\d\d)\)", text))
        if not listed:
            continue
        name = re.search(r'\.name = "([\w-]+)"', text).group(1)
        document = docs / (name + ".md")
        blocks = re.findall(r"```text\n(.*?)```", document.read_text(encoding="utf-8"), re.S)
        written = set(re.findall(r"^([A-Z]\d\d)  ", "\n".join(blocks), re.M))
        # Formulas that several tests use are in headers.
        for header in re.findall(r'#include "(\w+_formula\.h)"', text):
            text += (tests / header).read_text(encoding="utf-8")
        used = set(re.findall(r"\b(?:L|IMU_LINE)\((\w\d\d)\)", text))
        for what, difference in (
                (f"in {document.name}, not in {test.name}", written - listed),
                (f"in {test.name}, not in {document.name}", listed - written),
                (f"listed but not used in {test.name}", listed - used)):
            for line in sorted(difference):
                print(f"{line} is {what}", file=sys.stderr)
                errors += 1
    return int(errors != 0)


if __name__ == "__main__":
    sys.exit(main())
