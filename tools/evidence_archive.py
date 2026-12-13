#!/usr/bin/env python3
"""Copy, verify and restore bulk bench evidence outside the Git checkout."""
import argparse
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path, PurePosixPath
import re
import shutil
import subprocess
import tempfile

REPO = Path(__file__).resolve().parents[1]
SUFFIXES = (".tar.gz", ".jsonl.gz", ".wav")


def digest(path):
    checksum = hashlib.sha256()
    with path.open("rb") as handle:
        for block in iter(lambda: handle.read(4 * 1024 * 1024), b""):
            checksum.update(block)
    return checksum.hexdigest()


def git(repo, *args):
    return subprocess.check_output(["git", "-C", str(repo), *args])


def inventory(repo, revision):
    files = []
    for entry in git(repo, "ls-tree", "-rlz", revision, "docs/baselines").split(b"\0"):
        if not entry:
            continue
        metadata, raw_path = entry.split(b"\t", 1)
        _, kind, oid, size = metadata.split()
        path = raw_path.decode("utf-8")
        if kind == b"blob" and path.endswith(SUFFIXES):
            files.append({"path": path, "bytes": int(size), "git_blob_oid": oid.decode()})
    return files


def object_path(root, checksum):
    if not re.fullmatch(r"[0-9a-f]{64}", checksum):
        raise ValueError("Invalid SHA-256")
    path = root / "objects" / "sha256" / checksum[:2] / checksum
    if not path.resolve().is_relative_to(root.resolve()):
        raise ValueError("Archive object escapes archive root")
    return path


def read_manifest(path):
    record = json.loads(path.read_text())
    if record.get("schema_version") != 1:
        raise ValueError("Unsupported manifest version")
    seen = set()
    for item in record["files"]:
        name = PurePosixPath(item["path"])
        if (name.is_absolute() or ".." in name.parts or
                not name.parts or name.parts[:2] != ("docs", "baselines") or
                str(name) != item["path"] or str(name) in seen):
            raise ValueError("Invalid or duplicate source path")
        if not isinstance(item["bytes"], int) or item["bytes"] < 0:
            raise ValueError("Invalid byte count")
        seen.add(str(name))
        object_path(Path("."), item["sha256"])
    return record


def verify_item(root, item):
    path = object_path(root, item["sha256"])
    if path.stat().st_size != item["bytes"] or digest(path) != item["sha256"]:
        raise ValueError(f"Archive verification failed: {item['path']}")
    return path


def create(repo, root, manifest):
    repo, root = repo.resolve(), root.resolve()
    if root == repo or root.is_relative_to(repo) or repo.is_relative_to(root):
        raise ValueError("Archive root must be separate from the checkout")
    catalog = root / "catalogs" / manifest.name
    if manifest.exists() or catalog.exists():
        raise ValueError("Manifest/catalog already exists; choose a new snapshot name")
    commit = git(repo, "rev-parse", "HEAD").decode().strip()
    files = inventory(repo, commit)
    if not files:
        raise ValueError("No tracked bulk evidence found")
    if git(repo, "diff", "HEAD", "--name-only", "--", "docs/baselines").strip():
        raise ValueError("Commit or preserve baseline modifications before archiving")
    for index, item in enumerate(files, 1):
        source = repo / item["path"]
        if source.is_symlink() or source.stat().st_size != item["bytes"]:
            raise ValueError(f"Unexpected source: {source}")
        if git(repo, "hash-object", "--no-filters", str(source)).decode().strip() != item["git_blob_oid"]:
            raise ValueError(f"Source differs from recorded Git blob: {source}")
        before = source.stat()
        item["sha256"] = digest(source)
        target = object_path(root, item["sha256"])
        if target.exists():
            verify_item(root, item)
        else:
            target.parent.mkdir(parents=True, exist_ok=True)
            fd, temporary = tempfile.mkstemp(prefix=".copy-", dir=target.parent)
            try:
                with os.fdopen(fd, "wb") as handle, source.open("rb") as incoming:
                    shutil.copyfileobj(incoming, handle, 4 * 1024 * 1024)
                    handle.flush()
                    os.fsync(handle.fileno())
                temp_path = Path(temporary)
                if temp_path.stat().st_size != item["bytes"] or digest(temp_path) != item["sha256"]:
                    raise ValueError(f"Copy checksum mismatch: {source}")
                os.link(temp_path, target)  # Publish without replacing an existing object.
            finally:
                Path(temporary).unlink(missing_ok=True)
        after = source.stat()
        if (before.st_size, before.st_mtime_ns) != (after.st_size, after.st_mtime_ns):
            raise ValueError(f"Source changed during copy: {source}")
        if index % 10 == 0 or index == len(files):
            print(f"Copied and verified {index}/{len(files)} evidence files", flush=True)
    record = {
        "schema_version": 1,
        "archive_id": "cariboulite-evidence",
        "created_utc": datetime.now(timezone.utc).isoformat(),
        "source_commit": commit,
        "selection": {"tracked_directory": "docs/baselines", "suffixes": list(SUFFIXES)},
        "object_layout": "objects/sha256/<first-two-hex>/<sha256>",
        "source_files_removed": False,
        "files": files,
    }
    payload = json.dumps(record, indent=2) + "\n"
    catalog.parent.mkdir(parents=True, exist_ok=True)
    manifest.parent.mkdir(parents=True, exist_ok=True)
    # Exclusive publication preserves previous catalogs and manifests.
    with catalog.open("x") as handle:
        handle.write(payload)
    with manifest.open("x") as handle:
        handle.write(payload)
    return record


def verify(root, manifest):
    record = read_manifest(manifest)
    for item in record["files"]:
        verify_item(root, item)
    return record


def restore(root, manifest, destination):
    record = verify(root, manifest)
    # A fresh destination prevents overwriting checkout files or other evidence.
    destination.mkdir(parents=True, exist_ok=False)
    for item in record["files"]:
        target = destination / item["path"]
        target.parent.mkdir(parents=True, exist_ok=True)
        with target.open("xb") as handle, verify_item(root, item).open("rb") as source:
            shutil.copyfileobj(source, handle, 4 * 1024 * 1024)
        if digest(target) != item["sha256"]:
            raise ValueError(f"Restore checksum mismatch: {target}")
    return record


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    for command in ("create", "verify", "restore"):
        p = commands.add_parser(command)
        p.add_argument("--archive-root", type=Path, required=True)
        p.add_argument("--manifest", type=Path, required=True)
        if command == "create":
            p.add_argument("--repo", type=Path, default=REPO)
        if command == "restore":
            p.add_argument("--destination", type=Path, required=True)
    args = parser.parse_args()
    try:
        if args.command == "create":
            record = create(args.repo, args.archive_root, args.manifest)
        elif args.command == "verify":
            record = verify(args.archive_root, args.manifest)
        else:
            record = restore(args.archive_root, args.manifest, args.destination)
        print(f"{args.command}: {len(record['files'])} files, "
              f"{sum(i['bytes'] for i in record['files']):,} bytes")
    except (OSError, ValueError, subprocess.CalledProcessError) as error:
        parser.exit(1, f"Error: {error}\n")


if __name__ == "__main__":
    main()
