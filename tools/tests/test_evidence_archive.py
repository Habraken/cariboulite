#!/usr/bin/env python3
"""Exercise evidence preservation and recovery using a disposable repository."""
import importlib.util
import json
from pathlib import Path
import subprocess
import tempfile
import unittest

TOOL = Path(__file__).resolve().parents[1] / "evidence_archive.py"
spec = importlib.util.spec_from_file_location("evidence_archive", TOOL)
archive = importlib.util.module_from_spec(spec)
spec.loader.exec_module(archive)


class EvidenceArchiveTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.base = Path(self.temp.name)
        self.repo = self.base / "repo"
        self.repo.mkdir()
        self.payload = self.repo / "docs/baselines/run/captures.tar.gz"
        self.payload.parent.mkdir(parents=True)
        self.payload.write_bytes(b"raw evidence\x00\xff")
        self.payload.with_name("duplicate.wav").write_bytes(self.payload.read_bytes())
        self.payload.with_name("report.md").write_text("Retain this report in Git.\n")
        self.git("init", "-q")
        self.git("add", ".")
        self.git("-c", "user.name=Archive test", "-c", "user.email=test@example.invalid",
                 "-c", "commit.gpgsign=false", "commit", "-qm", "fixture")
        self.root = self.base / "archive"
        self.manifest = self.base / "catalog.json"

    def git(self, *args):
        return subprocess.check_output(["git", "-C", str(self.repo), *args])

    def create(self):
        return archive.create(self.repo, self.root, self.manifest)

    def test_roundtrip_deduplication_and_preserved_source(self):
        record = self.create()
        self.assertEqual(len(record["files"]), 2)
        self.assertEqual(len(list((self.root / "objects/sha256").glob("*/*"))), 1)
        self.assertEqual(self.payload.read_bytes(), b"raw evidence\x00\xff")
        self.assertEqual(json.loads((self.root / "catalogs/catalog.json").read_text()), record)
        destination = self.base / "restored"
        archive.restore(self.root, self.manifest, destination)
        for item in record["files"]:
            self.assertEqual((destination / item["path"]).read_bytes(), self.payload.read_bytes())
        with self.assertRaises(FileExistsError):
            archive.restore(self.root, self.manifest, destination)

    def test_corruption_blocks_verification_and_restore(self):
        item = self.create()["files"][0]
        archive.object_path(self.root, item["sha256"]).write_bytes(b"corrupt")
        with self.assertRaises(ValueError):
            archive.verify(self.root, self.manifest)
        destination = self.base / "restored"
        with self.assertRaises(ValueError):
            archive.restore(self.root, self.manifest, destination)
        self.assertFalse(destination.exists())

    def test_modified_source_blocks_publication(self):
        self.payload.write_bytes(b"local edits")
        with self.assertRaises(ValueError):
            self.create()
        self.assertFalse(self.manifest.exists())

    def test_catalog_cannot_be_overwritten(self):
        self.create()
        with self.assertRaises(ValueError):
            self.create()

    def test_invalid_paths_and_checksums_are_rejected(self):
        record = self.create()
        for invalid in ("../escape", "/tmp/escape", "docs/baselines/../../escape"):
            record["files"][0]["path"] = invalid
            self.manifest.write_text(json.dumps(record))
            with self.assertRaises(ValueError):
                archive.verify(self.root, self.manifest)
        with self.assertRaises(ValueError):
            archive.object_path(self.root, "../escape")

    def test_archive_cannot_live_in_checkout(self):
        with self.assertRaises(ValueError):
            archive.create(self.repo, self.repo / "archive", self.manifest)


if __name__ == "__main__":
    unittest.main()
