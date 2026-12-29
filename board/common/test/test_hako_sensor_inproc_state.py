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


def gps_velocity(line):
    """North and east in cm/s."""
    fields = line.split(b" gps ")[1].split()
    return [(v & 0xffff ^ 0x8000) - 0x8000 for v in (int(f, 16) for f in fields[7:9])]


def check_wind(program, config):
    base = "300 6 0 0,700 0 -3 0.5"
    others = ("300 6 0 0,700 0 3 0.5", "300 6 0 0", base + ",900 8 8 -1")
    with tempfile.TemporaryDirectory() as tmp:
        root = Path(tmp)
        record = root / "record"
        first, calm, windy = root / "first", root / "calm", root / "windy"
        for form in FORMS:
            run(program, config, form, record, "--save", f"0:{first}")

            def fly(wind, *options, start=first, **more):
                return run(program, config, form, record, "--restore", start, *(("--wind", wind) if wind else ()),
                           *options, **more)

            def rest(whole):
                lines = whole.splitlines(keepends=True)
                return b"".join(x for x in lines[:-1] if int(x.split()[0]) > 500000) + lines[-1]

            still = fly(None, "--save", f"500000:{calm}")
            blown = fly(base, "--save", f"500000:{windy}")
            compare(fly(base), blown, f"{form} the same wind twice")
            # The list is part of the state, zero wind is not another flight
            compare(fly("300 0 0 0").splitlines()[:-1], still.splitlines()[:-1], f"{form} no wind and zero wind")
            for a, b in zip(still.splitlines()[:-1], blown.splitlines()[:-1]):
                time = int(a.split()[0])
                if (a == b) != (time <= 300000) and time <= 320000:
                    raise AssertionError(f"{form}: the wind does not begin at 300 ms: {a!r} {b!r}")
            speed = []
            for wind in ("300 6 0 0", "300 0 6 0"):
                line = [x for x in fly(wind).splitlines() if b" gps " in x][-1]
                speed.append(gps_velocity(line))
            calm_speed = gps_velocity([x for x in still.splitlines() if b" gps " in x][-1])
            for axis in (0, 1):
                gain = [v - c for v, c in zip(speed[axis], calm_speed)]
                if gain[axis] < 5 or abs(gain[1 - axis]) * 4 > gain[axis]:
                    raise AssertionError(f"{form}: wind to {'NE'[axis]} changes the velocity by {gain} cm/s")
            results = {rest(blown)}
            for wind in others:
                whole = fly(wind)
                compare(fly(wind, start=windy), rest(whole), f"{form} {wind}")
                results.add(rest(whole))
            compare(fly(base, start=windy), rest(blown), f"{form} the saved wind")
            if len(results) != 1 + len(others):
                raise AssertionError(f"{form}: two winds give the same flight")
            late = "700 5 0 0"
            compare(fly(late, start=calm), rest(fly(late)), f"{form} wind after a calm save")
            compare(fly(None, start=calm), rest(still), f"{form} calm")
            for wind in (None, "300 5 0 0,700 0 -3 0.5", "100 1 0 0," + base):
                fly(wind, start=windy, refusal=b"HAKO_AIRCRAFT_WIND: the entries until")
            fly(base, start=calm, refusal=b"HAKO_AIRCRAFT_WIND: the entries until")
            print(f"{config} {form}: wind passed", flush=True)
        for wind in ("300", "300 1 2", "300 1 2 3 4", "300 1 2 nan", "300 1 2 1e999", "300 1 2 3,", ",300 1 2 3", "-1 1 2 3",
                     "300 1 2 3,200 1 2 3", "300 1 2 3,300 1 2 3", "300  1 2 3", "300:1:2:3", "99999999999999999999 1 2 3"):
            run(program, config, "worker", record, "--wind", wind, refusal=b"HAKO_AIRCRAFT_WIND: invalid entry")
        plain = root / "drone_config_0.json"
        source = config / plain.name if config.is_dir() else config
        text = source.read_text(encoding="utf-8")
        if '"enable_disturbance": true' not in text:
            raise AssertionError("the aircraft has no disturbance to turn off")
        plain.write_text(text.replace('"enable_disturbance": true', '"enable_disturbance": false'), encoding="utf-8")
        for name in ("controller", "param"):
            if (source.parent / name).exists():
                os.symlink(source.parent / name, root / name)
        run(program, plain, "worker", record, "--wind", base, refusal=b"enable_disturbance")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("program", type=Path)
    parser.add_argument("configs", nargs="+", type=Path)
    parser.add_argument("--old-library", type=Path)
    parser.add_argument("--wind", action="store_true", help="also check HAKO_AIRCRAFT_WIND; the aircraft has to lift off")
    args = parser.parse_args()
    for config in args.configs:
        check(args.program.resolve(), config, args.old_library.resolve() if args.old_library else None)
        if args.wind:
            check_wind(args.program.resolve(), config)


if __name__ == "__main__":
    main()
