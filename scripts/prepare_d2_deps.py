#!/usr/bin/env python3
"""Prepare the pinned ARM64 runtime without network access or hardware access."""
import argparse
import fcntl
import hashlib
import json
import os
from pathlib import Path, PurePosixPath
import shutil
import struct
import sys
import tarfile
import tempfile


def digest(path):
    result = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            result.update(block)
    return result.hexdigest()


def relative_path(name):
    path = PurePosixPath(name)
    if path.is_absolute() or not path.parts or ".." in path.parts:
        raise ValueError(f"Unsafe package path: {name}")
    return path


def verify_tree(directory, manifest):
    if not directory.is_dir() or directory.is_symlink():
        raise ValueError(f"Runtime directory missing or not a real directory: {directory}")
    for name, expected in manifest["files"].items():
        path = directory / relative_path(name)
        if path.is_symlink() or not path.is_file() or digest(path) != expected["sha256"]:
            raise ValueError(f"Runtime file missing or SHA256 mismatch: {path}")
    for name, target in manifest["symlinks"].items():
        path = directory / relative_path(name)
        if not path.is_symlink() or os.readlink(path) != target:
            raise ValueError(f"Runtime link missing or changed: {path}")
    if (directory / "VERSION_NUMBER").read_text().strip() != manifest["version"]:
        raise ValueError("ONNX Runtime version mismatch")
    with (directory / "lib/libonnxruntime.so.1.22.0").open("rb") as stream:
        header = stream.read(20)
    if len(header) != 20 or header[:6] != b"\x7fELF\x02\x01" or struct.unpack("<H", header[18:20])[0] != 183:
        raise ValueError("Expected a Linux AArch64 ELF runtime")


def unpack(archive, staging, manifest):
    expected = {**manifest["files"], **manifest["symlinks"]}
    with tarfile.open(archive, "r:gz") as package:
        seen = set()
        for member in package:
            parts = relative_path(member.name).parts
            if parts[0] != "onnxruntime":
                raise ValueError(f"Unexpected archive root: {member.name}")
            if member.isdir():
                continue
            name = str(PurePosixPath(*parts[1:]))
            if name not in expected or name in seen:
                raise ValueError(f"Unexpected or duplicate package member: {member.name}")
            seen.add(name)
            destination = staging / relative_path(name)
            destination.parent.mkdir(parents=True, exist_ok=True)
            if name in manifest["symlinks"]:
                if not member.issym() or member.linkname != manifest["symlinks"][name]:
                    raise ValueError(f"Unexpected package link: {member.name}")
                target = relative_path(member.linkname)
                destination.symlink_to(str(target))
            else:
                if not member.isfile():
                    raise ValueError(f"Expected a regular file: {member.name}")
                source = package.extractfile(member)
                with source, destination.open("wb") as output:
                    shutil.copyfileobj(source, output)
                destination.chmod(manifest["files"][name]["mode"])
        if seen != set(expected):
            raise ValueError("Incomplete ONNX Runtime package")
    verify_tree(staging, manifest)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="Verify package and installed runtime without writing files")
    args = parser.parse_args()
    root = Path(__file__).resolve().parent.parent
    packages = root / "library/packages"
    manifest = json.loads((packages / "onnxruntime-linux-aarch64-1.22.0.json").read_text())
    archive = packages / manifest["archive"]
    if digest(archive) != manifest["archive_sha256"]:
        raise ValueError(f"Dependency archive SHA256 mismatch: {archive}")
    destination = root / "library/inference_runtime/onnxruntime"
    if args.check:
        verify_tree(destination, manifest)
        print("[deps] ARM64 ONNX Runtime 1.22.0: package and installed files verified")
        return
    destination.parent.mkdir(parents=True, exist_ok=True)
    with (destination.parent / ".prepare-onnxruntime.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        try:
            verify_tree(destination, manifest)
        except ValueError:
            pass
        else:
            print(f"[deps] Reuse verified ARM64 ONNX Runtime: {destination}")
            return
        staging = Path(tempfile.mkdtemp(prefix=".onnxruntime-install-", dir=destination.parent))
        previous = None
        try:
            unpack(archive, staging, manifest)
            if destination.exists() or destination.is_symlink():
                previous = destination.parent / f"onnxruntime.previous-{staging.name.rsplit('-', 1)[-1]}"
                destination.rename(previous)
            try:
                staging.rename(destination)
            except OSError:
                if previous is not None:
                    previous.rename(destination)
                raise
        finally:
            if staging.exists():
                shutil.rmtree(staging)
        print(f"[deps] Prepared verified ARM64 ONNX Runtime: {destination}")
        if previous is not None:
            print(f"[deps] Previous runtime preserved: {previous}")


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, KeyError, tarfile.TarError) as error:
        print(f"[deps] {error}", file=sys.stderr)
        sys.exit(1)
