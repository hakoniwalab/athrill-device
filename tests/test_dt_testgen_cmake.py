"""Regression tests for generated CMake source paths (issue #189)."""
import json
import sys
import unittest
from pathlib import Path, PureWindowsPath
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import dt_testgen


class RenderCmakePaths(unittest.TestCase):
    def test_source_paths(self):
        for source, expected, path_type in [
            (r"C:\Users\Alice\build\test.c", "C:/Users/Alice/build/test.c", PureWindowsPath),
            (r"C:\Users\日本語\my build\test.c", "C:/Users/日本語/my build/test.c", PureWindowsPath),
            ("/tmp/my build/test.c", "/tmp/my build/test.c", Path),
        ]:
            with self.subTest(source=source):
                with patch.object(dt_testgen, "Path", path_type):
                    cmake = dt_testgen.render_cmake([{
                        "target": "trace_bus_test", "source": source,
                        "use_plugin": False, "cases": [],
                    }])
                self.assertIn(" " + json.dumps(expected, ensure_ascii=False) + ")",
                              cmake.splitlines()[1])


if __name__ == "__main__":
    unittest.main()
