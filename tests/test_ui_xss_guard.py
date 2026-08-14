import os
import re
import unittest


class XssGuardTests(unittest.TestCase):
    def test_innerhtml_assignments_are_only_known_static_or_clear(self):
        path = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "ui", "app.html"))
        with open(path, encoding="utf-8") as handle:
            source = handle.read()
        assignments = re.findall(r"(?:\w+\.)?innerHTML\s*=\s*([^;]+);", source, re.DOTALL)
        self.assertEqual(len(assignments), 3)
        # Allow two empty-string clears and one loading display built only from literals.
        clears = [rhs for rhs in assignments if rhs.strip() in ("''", '""')]
        static = [rhs for rhs in assignments if "Running safety checks" in rhs]
        self.assertEqual(len(clears), 2)
        self.assertEqual(len(static), 1)
        self.assertNotRegex(static[0], r"\b(res|data|message|detail|label|text)\b")


if __name__ == "__main__": unittest.main()
