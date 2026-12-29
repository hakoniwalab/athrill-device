#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""T4 of docs/design/state: a restore survives broken values, and each check of the state function is needed for that.

state_checks.py <test program of a part, built with the sanitizers>
"""
import os
import subprocess
import sys

SECONDS = 60    # of one block. Longer: the part does not stop.
CHECKS_SECONDS = 300    # of the list, which tries all broken states at once
# Only on Linux it is on by default. It takes ten times as long, and is not what this test looks for.
ENVIRONMENT = {**os.environ, "ASAN_OPTIONS": os.environ.get("ASAN_OPTIONS", "") + ":detect_stack_use_after_return=0"}


def run(program, *arguments, seconds=SECONDS):
    """(harm, output): harm is None if there was none."""
    try:
        done = subprocess.run([program, *arguments], capture_output=True, text=True, errors="replace", timeout=seconds,
            env=ENVIRONMENT)
    except subprocess.TimeoutExpired:
        return "does not stop", ""
    if done.returncode == 0:
        return None, done.stdout
    for line in done.stderr.splitlines():
        if "runtime error" in line or line.startswith("SUMMARY"):
            return line.rsplit("/", 1)[-1], done.stdout
    return "\n".join(done.stderr.splitlines()[:3]) or f"exit {done.returncode}", done.stdout


def find_harm(program, states, check=None):
    accepted = 0
    block = states // 20
    for first in range(0, states, block):
        harm, output = run(program, "--broken", str(first), str(first + block), *([check] if check else []))
        if harm:
            return harm, accepted
        accepted += int(output.rsplit(" broken states, ", 1)[1].split()[0])
    return None, accepted


def main():
    program = sys.argv[1]
    harm, output = run(program, "--checks", seconds=CHECKS_SECONDS)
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

    states = next(int(line.split()[1]) for line in lines if line.startswith("states "))
    harm, accepted = find_harm(program, states)
    if harm or not accepted:
        failed += 1
    print(f"{states} broken states, {accepted} accepted: {harm or 'no harm'}")
    for check in checks:
        harm, _ = find_harm(program, states, check)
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
