#!/usr/bin/env python3
"""Offline integration checks using an empty temporary checkout; no hardware."""
import hashlib
import io
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tarfile
import tempfile
import unittest


class PrepareDependenciesTest(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory(prefix="d2-deps-test-")
        self.addCleanup(self.temporary.cleanup)
        self.root = Path(self.temporary.name)
        source = Path(__file__).resolve().parent.parent
        (self.root / "scripts").mkdir()
        shutil.copy2(source / "scripts/prepare_d2_deps.py", self.root / "scripts/prepare_d2_deps.py")
        shutil.copytree(source / "library/packages", self.root / "library/packages")
        self.manifest_path = self.root / "library/packages/onnxruntime-linux-aarch64-1.22.0.json"
        self.manifest = json.loads(self.manifest_path.read_text())
        self.archive = self.root / "library/packages" / self.manifest["archive"]
        self.runtime = self.root / "library/inference_runtime/onnxruntime"

    def run_prepare(self, *args, success=True):
        result = subprocess.run([sys.executable, "-B", str(self.root / "scripts/prepare_d2_deps.py"), *args],
                                stdin=subprocess.DEVNULL, capture_output=True, text=True)
        if success:
            self.assertEqual(result.returncode, 0, result.stderr)
        else:
            self.assertNotEqual(result.returncode, 0, result.stdout)
        return result

    def test_empty_checkout_prepares_offline_and_preserves_links(self):
        self.run_prepare()
        self.run_prepare("--check")
        self.assertEqual(os.readlink(self.runtime / "lib/libonnxruntime.so"), "libonnxruntime.so.1")
        self.assertTrue((self.runtime / "LICENSE").is_file())
        self.assertTrue((self.runtime / "ThirdPartyNotices.txt").is_file())

    def test_valid_runtime_is_reused_and_check_is_read_only(self):
        self.run_prepare()
        before = {str(p.relative_to(self.root)): (p.lstat().st_ino, p.lstat().st_mtime_ns)
                  for p in self.root.rglob("*")}
        self.run_prepare("--check")
        self.assertIn("Reuse verified", self.run_prepare().stdout)
        after = {str(p.relative_to(self.root)): (p.lstat().st_ino, p.lstat().st_mtime_ns)
                 for p in self.root.rglob("*")}
        self.assertEqual(before, after)

    def test_check_on_missing_runtime_does_not_create_directories(self):
        self.run_prepare("--check", success=False)
        self.assertFalse(self.runtime.parent.exists())

    def test_corrupt_archive_fails_before_installing(self):
        with self.archive.open("r+b") as stream:
            stream.write(b"broken")
        result = self.run_prepare(success=False)
        self.assertIn("archive SHA256 mismatch", result.stderr)
        self.assertFalse(self.runtime.parent.exists())

    def test_corrupt_existing_runtime_is_preserved_and_replaced(self):
        self.run_prepare()
        old_license = self.runtime / "LICENSE"
        old_license.write_text("modified existing license\n")
        self.run_prepare("--check", success=False)
        self.run_prepare()
        self.run_prepare("--check")
        previous = list(self.runtime.parent.glob("onnxruntime.previous-*"))
        self.assertEqual(len(previous), 1)
        self.assertEqual((previous[0] / "LICENSE").read_text(), "modified existing license\n")

    def test_changed_library_link_is_detected_and_repaired(self):
        self.run_prepare()
        link = self.runtime / "lib/libonnxruntime.so"
        link.unlink()
        link.symlink_to("missing.so")
        self.run_prepare("--check", success=False)
        self.run_prepare()
        self.run_prepare("--check")

    def test_unsafe_archive_path_cannot_write_outside_staging(self):
        with tarfile.open(self.archive, "w:gz") as package:
            member = tarfile.TarInfo("onnxruntime/../../escaped-file")
            member.size = 3
            package.addfile(member, io.BytesIO(b"bad"))
        self.manifest["archive_sha256"] = hashlib.sha256(self.archive.read_bytes()).hexdigest()
        self.manifest_path.write_text(json.dumps(self.manifest))
        result = self.run_prepare(success=False)
        self.assertIn("Unsafe package path", result.stderr)
        self.assertFalse((self.runtime.parent / "escaped-file").exists())
        self.assertFalse(self.runtime.exists())
        self.assertFalse(list(self.runtime.parent.glob(".onnxruntime-install-*")))


if __name__ == "__main__":
    unittest.main(verbosity=2)
