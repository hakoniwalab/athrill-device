#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""T4 of docs/design/state: a restore survives broken values, and each check of the state function is needed for that.

state_checks.py <test program of a part, built with the sanitizers>
"""
import subprocess
import sys

STATES = 2000
BLOCK = 100
SECONDS = 10    # of one block. Longer: the part does not stop.


def run(program, *arguments, seconds=SECONDS):
    """(harm, output): harm is None if there was none."""
    try:
        done = subprocess.run([program, *arguments], capture_output=True, text=True, errors="replace", timeout=seconds)
    except subprocess.TimeoutExpired:
        return "does not stop", ""
    if done.returncode == 0:
        return None, done.stdout
    for line in done.stderr.splitlines():
        if "runtime error" in line or line.startswith("SUMMARY"):
            return line.rsplit("/", 1)[-1], done.stdout
    return "\n".join(done.stderr.splitlines()[:3]) or f"exit {done.returncode}", done.stdout


def find_harm(program, check=None):
    accepted = 0
    for first in range(0, STATES, BLOCK):
        harm, output = run(program, "--broken", str(first), str(first + BLOCK), *([check] if check else []))
        if harm:
            return harm, accepted
        accepted += int(output.rsplit(" broken states, ", 1)[1].split()[0])
    return None, accepted


def main():
    program = sys.argv[1]
    harm, output = run(program, "--checks", seconds=60)
    if harm:
        print(f"--checks: {harm}")
        return 1
    lines = output.splitlines()    # with messages of the model between them
    if "sanitized" not in lines:
        print("built without the sanitizers")
        return 77
    checks = [line[len("check "):] for line in lines if line.startswith("check ")]
    needless = dict(line[len("needless "):].split("\t") for line in lines if line.startswith("needless "))
    failed = 0

    harm, accepted = find_harm(program)
    if harm or not accepted:
        failed += 1
    print(f"{STATES} broken states, {accepted} accepted: {harm or 'no harm'}")
    for check in checks:
        harm, _ = find_harm(program, check)
        reason = needless.pop(check, None)
        good = (harm is None) == (reason is not None)
        failed += not good
        print(f"{'  ' if good else 'X '}without {check}: {harm or 'no harm'}{f' ({reason})' if reason else ''}")
    for check in needless:
        failed += 1
        print(f"X there is no check {check}")
    return failed != 0


if __name__ == "__main__":
    sys.exit(main())
