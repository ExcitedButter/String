from contextlib import contextmanager
import hashlib
import os
from pathlib import Path
import stat
import tempfile
import unittest
from unittest.mock import Mock, patch

from harness.io import atomic_json, digest, encoded, read_json


class IOTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory(prefix="h4d-io-")
        self.root = Path(self.temporary.name)
        self.path = self.root / "receipt.json"

    def tearDown(self):
        self.temporary.cleanup()

    def test_pretty_bytes_and_canonical_digest_remain_distinct_and_stable(self):
        value = {"z": [True, None, 1.25], "é": "Unicode ✓", "a": ("x", 2)}
        expected = ('{\n  "a": [\n    "x",\n    2\n  ],\n'
                    '  "z": [\n    true,\n    null,\n    1.25\n  ],\n'
                    '  "é": "Unicode ✓"\n}\n').encode("utf-8")
        canonical = '{"a":["x",2],"z":[true,null,1.25],"é":"Unicode ✓"}'.encode("utf-8")
        atomic_json(self.path, value)
        self.assertEqual(self.path.read_bytes(), expected)
        self.assertEqual(read_json(self.path), {**value, "a": ["x", 2]})
        self.assertEqual(encoded(value), canonical)
        self.assertEqual(digest(value), hashlib.sha256(canonical).hexdigest())

    def test_compact_is_opt_in_and_preserves_all_json_values(self):
        value = {"z": [True, None, 1.25], "é": "Unicode ✓", "a": ("x", 2)}
        atomic_json(self.path, value)
        pretty = self.path.read_bytes()
        atomic_json(self.path, value, compact=True)
        self.assertEqual(self.path.read_bytes(), encoded(value) + b"\n")
        self.assertEqual(read_json(self.path), {**value, "a": ["x", 2]})
        self.assertLess(len(self.path.read_bytes()), len(pretty))
        atomic_json(self.path, value)
        self.assertEqual(self.path.read_bytes(), pretty)

    def test_compact_invalid_json_or_unicode_fails_before_io(self):
        self.path.write_bytes(b"previous receipt")
        cases = [({"x": float("nan")}, ValueError), ({"x": float("inf")}, ValueError),
                 ({2: "x"}, ValueError), ({"x": set()}, ValueError),
                 ({"x": "\ud800"}, UnicodeEncodeError)]
        for value, error in cases:
            with self.subTest(value=value), patch("harness.io.tempfile.mkstemp") as temporary:
                with self.assertRaises(error) as caught:
                    atomic_json(self.path, value, compact=True)
                temporary.assert_not_called()
            try:
                encoded(value)
            except error as original:
                self.assertEqual(str(caught.exception), str(original))
            self.assertEqual(self.path.read_bytes(), b"previous receipt")

    def test_invalid_values_fail_before_temporary_creation_and_preserve_target(self):
        self.path.write_bytes(b"previous receipt")
        for value in ({"x": float("nan")}, {"x": float("inf")}, {2: "x"}, {"x": set()}):
            with self.subTest(value=value), patch("harness.io.tempfile.mkstemp") as temporary:
                with self.assertRaisesRegex(ValueError, "JSON must contain finite, plain values and string keys"):
                    atomic_json(self.path, value)
                temporary.assert_not_called()
            self.assertEqual(self.path.read_bytes(), b"previous receipt")

    def test_invalid_unicode_keeps_legacy_error_before_temporary_creation(self):
        self.path.write_bytes(b"previous receipt")
        cases = [({"x": "\ud800"}, "\\ud800", 6),
                 ({"\ud800": "x"}, "\\ud800", 2),
                 (["x", "\udfff"], "\\udfff", 6)]
        for value, character, position in cases:
            with self.subTest(character=character, position=position), patch("harness.io.tempfile.mkstemp") as temporary:
                with self.assertRaises(UnicodeEncodeError) as caught:
                    atomic_json(self.path, value)
                self.assertEqual(str(caught.exception),
                    "'utf-8' codec can't encode character '%s' in position %d: surrogates not allowed" %
                    (character, position))
                temporary.assert_not_called()
            self.assertEqual(self.path.read_bytes(), b"previous receipt")

    def test_write_sync_and_replace_failures_preserve_target_and_clean_temporary(self):
        real_fdopen = os.fdopen

        @contextmanager
        def failing_write(fd, *args, **kwargs):
            with real_fdopen(fd, *args, **kwargs) as stream:
                broken = Mock(wraps=stream)
                broken.write.side_effect = OSError("write failed")
                yield broken

        for operation, replacement in (("fdopen", failing_write), ("fsync", Mock(side_effect=OSError("sync failed"))),
                                       ("replace", Mock(side_effect=OSError("replace failed")))):
            self.path.write_bytes(b"previous receipt")
            for compact in (False, True):
                with self.subTest(operation=operation, compact=compact), patch("harness.io.os." + operation, replacement):
                    with self.assertRaises(OSError):
                        atomic_json(self.path, {"answer": 42}, compact=compact)
                self.assertEqual(self.path.read_bytes(), b"previous receipt")
                self.assertEqual(list(self.root.glob(".receipt.json.*")), [])

    def test_durability_order_and_temporary_permissions_are_preserved(self):
        fd, reference = tempfile.mkstemp(dir=self.root)
        reference_mode = stat.S_IMODE(os.fstat(fd).st_mode)
        os.close(fd)
        Path(reference).unlink()
        events = []
        real_fsync, real_replace = os.fsync, os.replace

        def sync(fd):
            events.append("directory_sync" if stat.S_ISDIR(os.fstat(fd).st_mode) else "file_sync")
            return real_fsync(fd)

        def replace(source, destination):
            events.append("replace")
            return real_replace(source, destination)

        for compact in (False, True):
            events.clear()
            with patch("harness.io.os.fsync", sync), patch("harness.io.os.replace", replace):
                atomic_json(self.path, {"answer": 42}, compact=compact)
            self.assertEqual(events, ["file_sync", "replace", "directory_sync"])
            self.assertEqual(stat.S_IMODE(self.path.stat().st_mode), reference_mode)

    def test_directory_sync_failure_preserves_committed_result(self):
        # After replace, a durability error must not roll back the new receipt.
        self.path.write_bytes(b"previous receipt")
        for compact in (False, True):
            with patch("harness.io.os.fsync", side_effect=[None, OSError("directory sync failed")]):
                with self.assertRaisesRegex(OSError, "directory sync failed"):
                    atomic_json(self.path, {"answer": 42}, compact=compact)
            self.assertEqual(read_json(self.path), {"answer": 42})
            self.assertEqual(list(self.root.glob(".receipt.json.*")), [])


if __name__ == "__main__":
    unittest.main()
