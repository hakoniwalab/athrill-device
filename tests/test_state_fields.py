"""Check small device models and, with the target's arguments, real state functions."""
# SPDX-License-Identifier: MIT

from pathlib import Path
import shutil
import subprocess
import sys
import tempfile


TOOL = Path(__file__).resolve().parents[1] / "tools/state_fields.py"
HEADER = """
typedef struct { uint16 number; } Entry;
"""
MODEL = """
#include "athrill_device_if.h"
#include "entry.h"
typedef struct {
    Entry items[2];
    struct { uint32 count; } inner;
    union { uint32 word; uint8 bytes[4]; };
    uint32 clock;
} Sample;

static void fields(void *instance, const AthrillStateIo *io)
{
    Sample *s = instance;
    for (int i = 0; i < 2; i++) {
        ATHRILL_STATE_U16(io, s, items[i].number, UINT16_MAX);
    }
    ATHRILL_STATE_U32(io, s, inner.count, 2);
    ATHRILL_STATE_U32(io, s, word, UINT32_MAX);
    ATHRILL_STATE_U32(io, s, clock, UINT32_MAX);
}
static const AthrillDeviceStateOps state = {
    ATHRILL_STATE_ABI, sizeof(state), "sample", 1, NULL, fields, NULL, NULL
};
"""
OMITTED = "sample.c Sample.bytes same storage as word\n"
VERSION = "sample 1 Sample.items[].number Sample.inner.count Sample.word Sample.clock\n"


def check_removed(args):
    # The target and core pass the same arguments as for their state-fields test.
    cases = {
        "arm_state.c": ("ATHRILL_STATE_U32(io, state, far, UINT32_MAX);", "ArmV5State.far"),
        "device.c": ("ATHRILL_STATE_U32(io, c, vector_null, UINT32_MAX);", "AthrillAintc.vector_null"),
        "cpuemu.cpp": ("ATHRILL_STATE_U64(io, device, intclock);", "DeviceClockType.intclock"),
    }
    with tempfile.TemporaryDirectory() as tmp:
        sources = {}
        for i, arg in enumerate(args[:]):
            source = Path(arg)
            if source.is_absolute() and source.suffix in (".c", ".cpp"):
                copy = Path(tmp) / source.name
                shutil.copyfile(source, copy)
                args[i] = str(copy)
                args.append("-I" + str(source.parent))
                sources[source.name] = copy
        if not sources.keys() & cases.keys():
            raise AssertionError("No source to change")
        for filename in sorted(sources.keys() & cases.keys()):
            source = sources[filename]
            line, member = cases[filename]
            original = source.read_text(encoding="utf-8")
            if original.count(line) != 1:
                raise AssertionError(f"Expected one {line} in {filename}")
            source.write_text(original.replace(line, ""), encoding="utf-8")
            result = subprocess.run([sys.executable, "-B", str(TOOL), *args], capture_output=True, text=True)
            expected = f"{filename}: {member} is missing"
            if result.returncode != 1 or expected not in result.stderr.splitlines():
                raise AssertionError(f"Expected {expected!r}, got {result.stderr!r}")
            source.write_text(original, encoding="utf-8")
            print(expected)


def main():
    if not shutil.which("clang"):
        print("Skipping state fields tests: clang is not installed.")
        return 77
    if sys.argv[1:]:
        check_removed(sys.argv[1:])
        return 0
    with tempfile.TemporaryDirectory() as tmp:
        root = Path(tmp)
        source = root / "sample.c"

        def check(expected=None, code=MODEL, header=HEADER, omitted=OMITTED, versions=VERSION, options=()):
            (root / "entry.h").write_text(header, encoding="utf-8")
            source.write_text(code, encoding="utf-8")
            (root / "state-not-saved.txt").write_text(omitted, encoding="utf-8")
            (root / "state-versions.txt").write_text(versions, encoding="utf-8")
            result = subprocess.run([sys.executable, "-B", str(TOOL), "--spec", str(root), *options, str(source)],
                                    capture_output=True, text=True)
            if expected is None:
                if result.returncode:
                    raise AssertionError(result.stderr)
            elif result.returncode != 1 or expected not in result.stderr:
                raise AssertionError(f"Expected {expected!r}, got {result.stderr!r}")

        check()
        check("Sample.extra is missing", code=MODEL.replace("uint32 clock;", "uint32 clock, extra;"))
        check("Sample.items[].extra is missing", header=HEADER.replace("number;", "number, extra;"))
        check("Sample.inner.extra is missing", code=MODEL.replace("count;", "count, extra;"))
        check("Sample.bytes is missing", omitted="")
        check("Sample.clock both saved and omitted", omitted=OMITTED + "sample.c Sample.clock set up\n")
        check("Sample.old does not exist", omitted=OMITTED + "sample.c Sample.old set up\n")
        changed = MODEL.replace("ATHRILL_STATE_U32(io, s, clock, UINT32_MAX);", "")
        omitted = OMITTED + "sample.c Sample.clock set up\n"
        check("sample version 1 changed", code=changed, omitted=omitted)
        check(code=changed.replace('"sample", 1', '"sample", 2'), omitted=omitted,
              versions=VERSION + "sample 2 Sample.items[].number Sample.inner.count Sample.word\n")

        part = """
#include "athrill_state.h"
typedef struct { uint32_t count; } Queue;
void save(const AthrillStateParts *parts, Queue *q)
{
    const AthrillStateIo *io = parts->begin(parts->context, "queue", "", "test", VERSION);
    uint32_t size = q->count;
    io->value(io->context, "size", ATHRILL_STATE_TYPE_U32, &size, UINT32_MAX);
    parts->end(parts->context);
}
"""
        options = ("-I", str(TOOL.parents[1] / "include"), "-DVERSION=1", "--root", "sample.c", "save", "Queue")
        alias = "sample.c Queue.count saved as size\n"
        check(code=part, options=options, omitted=alias, versions="queue/test 1 @size\n")
        check("Queue.count has no value named size", code=part.replace('"size"', '"length"'),
              options=options, omitted=alias, versions="queue/test 1 @length\n")
        check("Queue.extra is missing", code=part.replace("count;", "count, extra;"),
              options=options, omitted=alias, versions="queue/test 1 @size\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
