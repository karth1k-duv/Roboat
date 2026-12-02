"""Create and verify per-host archives for a Roboat run."""

import argparse
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import re


MANIFEST = "manifest.json"
HOSTS = ("boat", "dock")


def utc_now():
    return datetime.now(timezone.utc).isoformat()


def host_directory(root, run_id, host):
    if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]{0,79}", run_id):
        raise ValueError("Run ID must contain only letters, digits, underscores, or hyphens.")
    if host not in HOSTS:
        raise ValueError("Host must be boat or dock.")
    return root / run_id / host


def initialize(root, run_id, host, revision, run_type, ruleset, metadata):
    if not isinstance(metadata, dict):
        raise ValueError("Metadata must be a JSON object.")
    directory = host_directory(root, run_id, host)
    manifest = {
        "schema_version": 1, "run_id": run_id, "host": host, "revision": revision,
        "run_type": run_type, "ruleset": ruleset, "started_utc": utc_now(),
        "metadata": metadata, "files": None,
    }
    data = json.dumps(manifest, indent=2, allow_nan=False) + "\n"
    directory.mkdir(parents=True)
    (directory / MANIFEST).write_text(data, encoding="utf-8")
    return directory


def fingerprints(directory):
    files = {}
    for path in sorted(directory.rglob("*")):
        relative = path.relative_to(directory).as_posix()
        if path.is_symlink() or not path.resolve().is_relative_to(directory.resolve()):
            raise ValueError(f"Run contains a linked path: {relative}")
        if path.is_file() and relative not in (MANIFEST, ".manifest.tmp"):
            with path.open("rb") as stream:
                files[relative] = {
                    "sha256": hashlib.file_digest(stream, "sha256").hexdigest(),
                    "bytes": path.stat().st_size,
                }
    return files


def load_manifest(directory):
    manifest = json.loads((directory / MANIFEST).read_text(encoding="utf-8"))
    if (manifest["schema_version"], manifest["run_id"], manifest["host"]) != (
        1, directory.parent.name, directory.name
    ):
        raise ValueError(f"Manifest identity does not match {directory}.")
    return manifest


def seal(directory):
    manifest = load_manifest(directory)
    if manifest["files"] is not None:
        raise ValueError("Run is already sealed.")
    manifest.update(files=fingerprints(directory), sealed_utc=utc_now())
    temporary = directory / ".manifest.tmp"
    with temporary.open("x", encoding="utf-8") as stream:
        stream.write(json.dumps(manifest, indent=2, allow_nan=False) + "\n")
    temporary.replace(directory / MANIFEST)


def verify(directory):
    manifest = load_manifest(directory)
    expected = manifest["files"]
    if expected is None:
        raise ValueError("Seal the run before verifying it.")
    actual = fingerprints(directory)
    differences = sorted(path for path in expected.keys() | actual.keys()
                         if expected.get(path) != actual.get(path))
    if differences:
        raise ValueError("Changed, added, or missing files: " + ", ".join(differences))
    return len(actual)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    for command in ("init", "seal", "verify"):
        sub = commands.add_parser(command)
        sub.add_argument("root", type=Path)
        sub.add_argument("run_id")
        sub.add_argument("host", choices=HOSTS)
        if command == "init":
            sub.add_argument("--revision", required=True)
            sub.add_argument("--type", choices=("simulation", "bench", "field"), required=True)
            sub.add_argument("--ruleset", required=True)
            sub.add_argument("--metadata", type=Path)
    args = parser.parse_args()
    try:
        directory = host_directory(args.root, args.run_id, args.host)
        if args.command == "init":
            metadata = json.loads(args.metadata.read_text(encoding="utf-8")) if args.metadata else {}
            initialize(args.root, args.run_id, args.host, args.revision, args.type, args.ruleset, metadata)
        elif args.command == "seal":
            seal(directory)
        else:
            print(f"Verified {verify(directory)} files in {directory}")
    except (OSError, ValueError, KeyError, TypeError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()
