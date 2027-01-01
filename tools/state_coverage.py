#!/usr/bin/env python3
"""Check that each built-in model can be saved, and has a state specification with a registered test."""
# SPDX-License-Identifier: MIT

import argparse
import json
from pathlib import Path
import re
import subprocess
import sys

from dt_testgen import Fdt, compatible, is_model_instance


ROOT = Path(__file__).resolve().parents[1]
SPECS = "docs/design/state/README.md"
LIST = "docs/spec/state-missing.txt"


def read(path):
    return path.read_text(encoding="utf-8")


def built_in(root):
    """The registry of athrill_device.c: model -> its compatibles. Test models and structure are left out."""
    text = read(root / "src/athrill_device.c")
    names = {name: re.findall(r'"([^"]+)"', re.sub(r"/\*.*?\*/", "", values, flags=re.S)) for name, values in
             re.findall(r"static const char \*const (\w+)\[\]\s*=\s*\{(.*?)\};", text, re.S)}
    table = re.search(r"builtin_models\[\] = \{\n(.*?)\n\};", text, re.S)[1]
    models, structure = {}, set()
    for line in table.splitlines():
        entry = re.fullmatch(r"\s*\{ (\w+), .*, &(\w+) \},?", line)
        if not entry:
            sys.exit(f"src/athrill_device.c: not understood in builtin_models: {line.strip()}")
        values = names[entry[1]]
        if entry[2] == "structural_model":
            structure.update(values)
        elif not values[0].startswith("athrill,test-"):
            name = entry[2].removeprefix("athrill_device_").removesuffix("_model")
            models.setdefault(name, []).extend(values)
    return models, structure


def state_of(name, sources):
    """The file of a model, and the type and version of its state."""
    for path, text in sources.items():
        model = re.search(rf"AthrillDeviceModelOps athrill_device_{name}_model\s*=\s*\{{(.*?)\n\}};", text, re.S)
        if model:
            for state in re.findall(r"&(\w+)", model[1]):
                found = re.search(rf'AthrillDeviceStateOps {state}\s*=\s*\{{[^"}}]*"([^"]+)",\s*(\d+)', text)
                if found:
                    return path, found[1], int(found[2])
            return path, None, None
    sys.exit(f"{name}: its AthrillDeviceModelOps is not found in src/models")


def lacks(root, registered):
    """model -> what it lacks"""
    rows = re.findall(r"^\| \[[^]]*\]\(([^)]*\.md)\) \| ([^|]*)\|", read(root / SPECS), re.M)
    sources = {path.name: read(path) for path in sorted((root / "src/models").glob("*.c"))}
    result = {}
    for name in built_in(root)[0]:
        source, kind, version = state_of(name, sources)
        if version == 0:    # it says that it has no state
            result[name] = []
            continue
        specs = [spec for spec, files in rows if f"`{source}`" in files and (root / SPECS).with_name(spec).is_file()]
        if len(specs) > 1:  # several models in one file: the specification names the saved type
            specs = [spec for spec in specs if kind and kind in read((root / SPECS).with_name(spec))]
        # a test for the specification, or one generated for the part
        tests = ["state-spec-" + spec.removesuffix(".md").replace("-", "_") for spec in specs]
        tests += ["uart-snapshot-" + source.removesuffix(".c")] if specs else []
        result[name] = [what for what, there in (
            ("no saved state (AthrillDeviceModelOps.state)", kind),
            (f"no specification that names {source} in {SPECS}", specs),
            (f"no registered test {tests[0] if tests else 'state-spec-<specification>'}",
             any(test in registered for test in tests))) if not there]
    return result


def check(root, registered):
    models, structure = built_in(root)
    missing = lacks(root, registered)
    listed, boards = set(), []
    for line in read(root / LIST).splitlines():
        words = line.split("#")[0].split()
        if len(words) == 2 and words[0] == "board":
            boards.append(words[1])
        elif len(words) == 1:
            listed.add(words[0])
        elif words:
            sys.exit(f"{LIST}: not understood: {line}")
    errors = [f"{name}: {what}" for name, all_of_it in missing.items() if name not in listed for what in all_of_it]
    errors += [f"{name}: nothing is missing any more, take it out of {LIST}" if name in missing else
               f"{name}: no such model, take it out of {LIST}" for name in sorted(listed) if not missing.get(name)]
    model_of = {value: name for name, values in models.items() for value in values}
    for board in boards:
        for node in Fdt(root / board).nodes:
            values = compatible(node)
            if not is_model_instance(node) or "athrill,structural" in node.properties or structure & set(values):
                continue
            name = next((model_of[value] for value in values if value in model_of), None)
            if name is None:
                errors.append(f"{board}: {node.path}: {values[0]} is not a built-in model, so it is not checked")
            elif missing[name]:
                errors.append(f"{board}: {node.path}: {name} cannot be saved yet")
    return errors, len(models), len(listed), len(boards)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ctest", required=True, help="the ctest program, run in the build directory")
    args = parser.parse_args()
    shown = json.loads(subprocess.run([args.ctest, "--show-only=json-v1"], check=True, capture_output=True).stdout)
    errors, models, listed, boards = check(ROOT, {test["name"] for test in shown["tests"]})
    for error in errors:
        print("ERROR:", error)
    print(f"{models} built-in models, {listed} not done yet, {boards} boards declared complete")
    return bool(errors)


if __name__ == "__main__":
    sys.exit(main())
