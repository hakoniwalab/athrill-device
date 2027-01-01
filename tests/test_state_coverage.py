#!/usr/bin/env python3
"""tools/state_coverage.py names what is missing: each of the three things is taken away once."""
# SPDX-License-Identifier: MIT

from pathlib import Path
import shutil
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import state_coverage

MODEL = "stm32_iwdg"
TEST = "state-spec-" + MODEL
BOARD = "board boards/pixhawk4/pixhawk4.dtb\n"
README = "docs/design/state/README.md"


class Coverage(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)
        for name in ("src", "docs/design/state", "boards/pixhawk4"):
            shutil.copytree(ROOT / name, self.root / name)
        specs = (self.root / README).parent.glob("*.md")
        self.tests = {"state-spec-" + spec.stem.replace("-", "_") for spec in specs}
        self.write_list("")
        missing = state_coverage.lacks(self.root, self.tests)
        self.todo = "".join(name + "\n" for name, what in missing.items() if what)
        self.write_list(self.todo + BOARD)
        self.assertEqual(self.errors(), [])

    def write_list(self, text):
        path = self.root / state_coverage.LIST
        path.parent.mkdir(exist_ok=True)
        path.write_text(text, encoding="utf-8")

    def replace(self, name, old, new):
        path = self.root / name
        text = path.read_text(encoding="utf-8")
        self.assertIn(old, text)
        path.write_text(text.replace(old, new), encoding="utf-8")

    def errors(self):
        return state_coverage.check(self.root, self.tests)[0]

    def refused(self, what):
        """The model and the board that has it are named. In the list, the board still is."""
        errors = self.errors()
        self.assertEqual(len(errors), 2, errors)
        self.assertTrue(errors[0].startswith(f"{MODEL}: {what}"), errors)
        self.assertIn(f"{MODEL} cannot be saved yet", errors[1])
        self.write_list(self.todo + MODEL + "\n" + BOARD)
        self.assertEqual(self.errors(), errors[1:])

    def test_state(self):
        self.replace(f"src/models/{MODEL}.c", "&iwdg_state", "NULL")
        self.refused("no saved state")

    def test_specification_not_in_table(self):
        self.replace(README, f"`{MODEL}.c`", "`other.c`")
        self.tests.add("state-spec-other")
        errors = self.errors()
        self.assertIn(f"{MODEL}: no specification that names {MODEL}.c in {README}", errors)

    def test_registered_test(self):
        self.tests.remove(TEST)
        self.refused(f"no registered test {TEST}")

    def test_generated_test(self):
        self.tests.remove("state-spec-nxp_lpuart")
        self.assertEqual(self.errors(), ["nxp_lpuart: no registered test state-spec-nxp_lpuart"])
        self.tests.add("uart-snapshot-nxp_lpuart")
        self.assertEqual(self.errors(), [])

    def test_list_only_gets_shorter(self):
        self.write_list(self.todo + MODEL + "\nno_such_model\n")
        errors = self.errors()
        self.assertEqual(len(errors), 2, errors)
        self.assertTrue(errors[0].startswith("no_such_model: no such model"), errors)
        self.assertTrue(errors[1].startswith(f"{MODEL}: nothing is missing any more"), errors)


if __name__ == "__main__":
    unittest.main()
