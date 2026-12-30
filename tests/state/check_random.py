#!/usr/bin/env python3
"""Find unordered random draws. Usage: check_random.py <directory of the tests>"""
# SPDX-License-Identifier: MIT

from pathlib import Path
import re
import sys


def conflict(expr):
    if expr.count("@") < 2:
        return False
    # Split at the lowest precedence first. Each @ is one draw or a group of ordered draws.
    depth = colon = 0
    for i, token in enumerate(expr):
        if token == "," and not depth:
            return ("@" in expr[:i] and "@" in expr[i+1:]) or conflict(expr[:i]) or conflict(expr[i+1:])
        depth += (token == "?") - (token == ":")
        if token == ":" and not depth and not colon:
            colon = i
    if colon:
        start = expr.index("?")
        return conflict(expr[:start]) or conflict(expr[start+1:colon]) or conflict(expr[colon+1:])
    for i, token in enumerate(expr):
        if token in ("&&", "||"):
            return conflict(expr[:i]) or conflict(expr[i+1:])
    return True


def check(text):
    literals = r"""//[^\n]*|/\*.*?\*/|"(?:\\.|[^"\\])*"|'(?:\\.|[^'\\])*'"""
    text = re.sub(literals, lambda m: " " + "\n" * m[0].count("\n"), text, flags=re.S)
    draws = {"part_random", "PART_PICK"}
    draws.update(re.findall(r"\b(\w+)\s*\((?:[^();{}]|\([^()]*\))*\bPartRandom\s*\*", text))
    objects = set()

    def directive(match):
        definition = re.match(r"\s*#\s*define\s+(\w+)(\([^)]*\))?[ \t]*(.*)", match[0], re.S)
        if definition and draws.intersection(re.findall(r"\w+", definition[3])):
            draws.add(definition[1])
            if not definition[2] and "(" in definition[3]:
                objects.add(definition[1])
            return definition[3] + ";"
        return "\n" * match[0].count("\n")

    text = re.sub(r"(?m)^[ \t]*#(?:[^\n]*\\\n)*[^\n]*", directive, text)
    tokens = re.finditer(r"\w+|&&|\|\||\S", text)
    errors = []
    close = {"(": ")", "[": "]", "{": "}"}

    def group(end="", initializer=False):
        expr, line, bad, declaration = [], None, False, False
        for match in tokens:
            word = match[0]
            if word == end:
                break
            prev = expr[-1] if expr else ""
            block = word == "{" and not initializer and prev not in ("cast", "=", ",")
            if word == "=" and len(expr) == 2 and expr[0] != "return" and expr[1].isidentifier():
                declaration = True
            label = word == ":" and expr and expr[0] in ("case", "default")
            if word in (";", "else") or block or label or (word == "," and declaration):
                if bad or conflict(expr):
                    errors.append(line)
                expr, line, bad, declaration = [], None, False, word == ","
                if block:
                    group("}")
                continue
            if word in close:
                inner, wrong, first = group(close[word], word == "{")
                if prev in ("if", "while", "switch", "for"):
                    if wrong:
                        errors.append(first)
                    expr = []
                    continue
                bad |= wrong
                if prev in draws or inner:
                    line = line or (text.count("\n", 0, match.start()) + 1 if prev in draws else first)
                    expr.append("@")
                word = "cast" if word == "(" and prev in ("return", "=", "?", ":", ",", "") else close[word]
            elif word in objects:
                line = line or text.count("\n", 0, match.start()) + 1
                word = "@"
            expr.append(word)
        return "@" in expr, bad or conflict(expr), line

    _, bad, line = group()
    if bad:
        errors.append(line)
    return errors


def main():
    for snippet in (
            "f(part_random(r, 2), PART_PICK(r, a));",
            "return (PartEvent){A, part_random(r, 2), part_random(r, 3)};",
            "uint32 next(int n, PartRandom *r); return next(1, r) << next(2, r);",
            "x = ok ? PART_PICK(r, a) + PART_PICK(r, b) : 0;",
            "f(ok ? PART_PICK(r, a) : 0, part_random(r, 2));",
            "#define DRAW(r) part_random(r, 3)\nx = DRAW(r) | DRAW(r);",
            "#define DRAW part_random(r, 3)\nx = DRAW + DRAW;"):
        assert check(snippet), snippet
    for snippet in (
            "if (part_random(r, 2)) return part_random(r, 3);",
            "case 1: return part_random(r, 2) ? 1 : part_random(r, 3);",
            "x = part_random(r, 2) ? PART_PICK(r, a) : PART_PICK(r, b);",
            "x = part_random(r, 2) && part_random(r, 3) || part_random(r, 4);",
            "uint32 a = part_random(r, 2), b = part_random(r, 3);",
            "x = part_random(r, part_random(r, 2) ? 4 : 8);"):
        assert not check(snippet), snippet
    errors = 0
    tests = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).parent
    for test in sorted(tests.glob("*.[ch]")):
        for line in check(test.read_text(encoding="utf-8")):
            print(f"{test}:{line}: unordered random calls", file=sys.stderr)
            errors += 1
    return int(errors != 0)


if __name__ == "__main__":
    sys.exit(main())
