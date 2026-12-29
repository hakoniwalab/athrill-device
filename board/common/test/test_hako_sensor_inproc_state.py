#!/usr/bin/env python3
# Copyright 2026 Hakoniwa Laboratory; SPDX-License-Identifier: MIT
"""Compare exact continuations in separate processes with the same initial clock and noise."""
import argparse
import os
from pathlib import Path
import subprocess
import sys
import tempfile


FORMS = ("worker", "sync", "physics:1000", "physics:10000")
END = 1200000


def run(program, config, form, record, *options, refusal=None, env=None):
    result = subprocess.run([program, config, form, str(END), record, *options],
                            capture_output=True, timeout=30, env=env)
    if refusal is not None:
        if not result.returncode or refusal not in result.stderr:
            raise AssertionError(f"{form}: expected {refusal!r}, got {result.stderr!r}")
        return
    if result.returncode:
        raise AssertionError(f"{form}: {result.stderr.decode(errors='replace')}")
    return record.read_bytes()


def compare(actual, expected, where):
    if actual != expected:
        for a, b in zip(actual.splitlines(), expected.splitlines()):
            if a != b:
                raise AssertionError(f"{where}: {a!r} != {b!r}")
        raise AssertionError(f"{where}: different record lengths")


def check(program, config, old_library):
    with tempfile.TemporaryDirectory() as tmp:
        root = Path(tmp)
        record = root / "record"
        for i, form in enumerate(FORMS):
            # The service starts with a wall-clock epoch and may choose random seeds.
            # Start both runs from the same untouched world, including that epoch.
            first = root / "first"
            original = run(program, config, form, record, "--save", f"0:{first}")
            start = ("--restore", first)
            baseline = run(program, config, form, record, *start)
            compare(baseline, original, f"{form} at zero")
            lines = baseline.splitlines(keepends=True)
            times = [int(line.split()[0]) for line in lines[:-1]]
            if len(times) < 3 or times[0] != 0 or times[1] <= 200 or not lines[-1].startswith(b"state "):
                raise AssertionError(f"{form}: expected timed samples and a final state")
            sample = times[1]
            cuts = (sample - 100, sample, sample + 100, 730000, END)
            options = []
            for cut in cuts:
                options.extend(("--save", f"{cut}:{root / str(cut)}"))
            compare(run(program, config, form, record, *start, *options), baseline, f"{form} with saves")
            for cut in cuts:
                expected = b"".join(line for time, line in zip(times, lines) if time > cut) + lines[-1]
                compare(run(program, config, form, record, "--restore", root / str(cut)),
                        expected, f"{form} at {cut}")
            damaged = root / "damaged"
            damaged.write_bytes(first.read_bytes()[:-1])
            run(program, config, form, record, "--restore", damaged, refusal=b"damaged snapshot")
            other = FORMS[(i + 1) % len(FORMS)]
            reason = b"worker setting differs" if i == 0 else b"physics cycle differs"
            run(program, config, other, record, *start, refusal=reason)
            print(f"{config} {form}: six continuations and refusals passed", flush=True)
        if old_library:
            env = os.environ.copy()
            if sys.platform == "darwin":
                env["DYLD_LIBRARY_PATH"] = str(old_library.parent)
            elif sys.platform == "win32":
                env["PATH"] = str(old_library.parent) + os.pathsep + env["PATH"]
            else:
                env["LD_LIBRARY_PATH"] = str(old_library.parent)
            run(program, config, "worker", record, refusal=b"hako_aircraft_service_state", env=env)
            print("missing hako_aircraft_service_state refused")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("program", type=Path)
    parser.add_argument("configs", nargs="+", type=Path)
    parser.add_argument("--old-library", type=Path)
    args = parser.parse_args()
    for config in args.configs:
        check(args.program.resolve(), config, args.old_library.resolve() if args.old_library else None)


if __name__ == "__main__":
    main()
