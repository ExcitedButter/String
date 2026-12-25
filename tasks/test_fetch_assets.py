import argparse, hashlib, importlib.util, io, json, tarfile, tempfile, unittest
from unittest.mock import patch
from pathlib import Path

SPEC = importlib.util.spec_from_file_location(
    "fetch_assets", Path(__file__).resolve().parent / "fetch_assets.py"
)
m = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(m)
h = lambda b: hashlib.sha256(b).hexdigest()


class PayloadInstallTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.old = m.ROOT
        m.ROOT = Path(self.tmp.name)
        self.root = m.ROOT
        (self.root / "box").mkdir()
        self.off = self.root / "offline"
        self.off.mkdir()
        self.args = argparse.Namespace(verify=False, from_dir=self.off, keep_downloads=False)

    def tearDown(self):
        m.ROOT = self.old
        self.tmp.cleanup()

    def fixture(self, members=None):
        files = {"manifest.json": b'{"case":"box"}', "geometry/a.bin": bytes(range(256)) * 10}
        raw = json.dumps(
            {"files": [{"path": p, "bytes": len(b), "sha256": h(b)} for p, b in files.items()]}
        ).encode()
        (self.root / "box/files.json").write_bytes(raw)
        out = io.BytesIO()
        with tarfile.open(fileobj=out, mode="w") as tf:
            for name, b in (members or files).items():
                item = tarfile.TarInfo(name)
                item.size = len(b)
                tf.addfile(item, io.BytesIO(b))
        blob = out.getvalue()
        parts = []
        for i, start in enumerate(range(0, len(blob), 701)):
            b = blob[start : start + 701]
            name = f"box.part{i:03}"
            (self.off / name).write_bytes(b)
            parts.append({"name": name, "bytes": len(b), "sha256": h(b)})
        return {
            "files_manifest": "box/files.json",
            "files_manifest_sha256": h(raw),
            "parts": parts,
        }, files

    def test_split_tar_install_and_idempotent_verification(self):
        row, files = self.fixture()
        m.install("box", row, self.args, None, None)
        for p, b in files.items():
            self.assertEqual((self.root / "box/replay" / p).read_bytes(), b)
        self.args.verify = True
        m.install("box", row, self.args, None, None)

    def test_modified_destination_is_preserved(self):
        row, _ = self.fixture()
        p = self.root / "box/replay/manifest.json"
        p.parent.mkdir()
        p.write_bytes(b"user edit")
        with self.assertRaisesRegex(ValueError, "conflicts"):
            m.install("box", row, self.args, None, None)
        self.assertEqual(p.read_bytes(), b"user edit")
        self.assertFalse((p.parent / "geometry").exists())

    def test_archive_traversal_is_rejected(self):
        row, _ = self.fixture({"../escape": b"bad"})
        with self.assertRaisesRegex(ValueError, "Unsafe"):
            m.install("box", row, self.args, None, None)
        self.assertFalse((self.root / "escape").exists())

    def test_corrupt_part_is_rejected(self):
        row, _ = self.fixture()
        (self.off / row["parts"][0]["name"]).write_bytes(b"bad")
        with self.assertRaisesRegex(ValueError, "invalid offline"):
            m.install("box", row, self.args, None, None)

    def test_symlink_destination_is_rejected(self):
        row, _ = self.fixture()
        outside = self.root / "elsewhere"
        outside.mkdir()
        (self.root / "box/replay").symlink_to(outside, target_is_directory=True)
        with self.assertRaisesRegex(ValueError, "Symlink"):
            m.install("box", row, self.args, None, None)
        self.assertEqual(list(outside.iterdir()), [])

    def test_committed_metadata_override_survives_install(self):
        row, _ = self.fixture()
        p = self.root / "box/replay/manifest.json"
        p.parent.mkdir()
        b = b'{"experience":"../experience/schemas"}'
        p.write_bytes(b)
        row["repository_overrides"] = {"manifest.json": {"bytes": len(b), "sha256": h(b)}}
        m.install("box", row, self.args, None, None)
        self.assertEqual(p.read_bytes(), b)
        self.assertTrue((p.parent / "geometry/a.bin").exists())
        self.args.verify = True
        m.install("box", row, self.args, None, None)

    def test_changed_committed_override_is_rejected(self):
        row, _ = self.fixture()
        p = self.root / "box/replay/manifest.json"
        p.parent.mkdir()
        p.write_bytes(b"edit")
        row["repository_overrides"] = {"manifest.json": {"bytes": 1, "sha256": h(b"x")}}
        with self.assertRaisesRegex(ValueError, "override missing or changed"):
            m.install("box", row, self.args, None, None)

    def test_install_path_places_a_task_payload(self):
        row, files = self.fixture()
        row["install_path"] = "box/pour/run"
        m.install("box", row, self.args, None, None)
        for p, b in files.items():
            self.assertEqual((self.root / "box/pour/run" / p).read_bytes(), b)
        self.assertFalse((self.root / "box/replay").exists())
        self.assertEqual(sorted(p.name for p in (self.root / "box/pour").iterdir()), ["run"])
        self.args.verify = True
        m.install("box", row, self.args, None, None)

    def test_task_payload_is_named_not_all_and_uses_its_release(self):
        row, _ = self.fixture()
        row.update(install_path="box/pour", release_tag="task-tag", in_all=False)
        (self.root / "downloads.json").write_text(
            json.dumps({"release_tag": "objects", "repository": "o/r", "cases": {"task": row}})
        )
        calls, tags = [], []
        with (
            patch.object(m, "install", lambda c, r, a, assets, t: calls.append((c, assets()))),
            patch.object(m, "remote_assets", lambda meta, token, tag=None: tags.append(tag) or {}),
        ):
            with patch("sys.argv", ["fetch_assets.py", "--all"]), self.assertRaises(SystemExit):
                m.main()
            self.assertEqual(calls, [])
            with patch("sys.argv", ["fetch_assets.py", "task"]):
                m.main()
        self.assertEqual([c for c, _ in calls], ["task"])
        self.assertEqual(tags, ["task-tag"])

    def test_online_parts_are_released_including_tar_padding(self):
        row, _ = self.fixture()
        self.args.from_dir = None
        previous = []

        def acquire(part, cache, *rest):
            if previous:
                self.assertFalse(previous[-1].exists())
            path = cache / part["name"]
            path.write_bytes((self.off / part["name"]).read_bytes())
            previous.append(path)
            return path

        with patch.object(m, "get_part", acquire):
            m.install("box", row, self.args, None, None)
        self.assertEqual(len(previous), len(row["parts"]))
        self.assertFalse(any(p.exists() for p in previous))

    def test_external_root_reads_original_overrides_and_preserves_offline_files(self):
        row, _ = self.fixture()
        src = self.root / "box/replay/manifest.json"
        src.parent.mkdir()
        src.write_bytes(b"corrected")
        row["repository_overrides"] = {"manifest.json": {"bytes": 9, "sha256": h(b"corrected")}}
        self.args.root = self.root / "external" / "test tasks"
        m.install("box", row, self.args, None, None)
        self.assertEqual((self.args.root / "box/replay/manifest.json").read_bytes(), b"corrected")
        self.assertFalse((src.parent / "geometry").exists())
        self.assertEqual(len(list(self.off.iterdir())), len(row["parts"]))
        self.args.verify = True
        m.install("box", row, self.args, None, None)


if __name__ == "__main__":
    unittest.main()
