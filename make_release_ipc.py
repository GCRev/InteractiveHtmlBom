#!/usr/bin/env python3
"""Build the KiCad PCM package zip for InteractiveHtmlBom IPC plugin.

    python make_release_ipc.py            # writes releases/ipc/InteractiveHtmlBom-<ver>-ipc-pcm.zip
    python make_release_ipc.py --list     # show what would go in, write nothing
"""
from __future__ import annotations

import argparse
import hashlib
import json
import re
import shutil
import sys
import tempfile
import zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent

ROOT_FILES = ("metadata.json", "LICENSE")
TREES = ("plugins", "resources")
REQUIRED_TREES = ("plugins",)
SKIP_DIRS = {"__pycache__"}
SKIP_SUFFIXES = {".pyc", ".pyo", ".ini"}
FIXED_TIME = (1980, 1, 1, 0, 0, 0)
# Dev-only files at the top of InteractiveHtmlBom/ that shouldn't ship in
# the PCM package (final-review #22).
DEV_CLUTTER_NAMES = {"Run.bat", "dialog_test.py", ".gitattributes"}


class BuildError(Exception):
    pass


def _load_json(path: Path):
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except FileNotFoundError:
        raise BuildError(f"missing {path}") from None
    except ValueError as exc:
        raise BuildError(f"{path} is not valid JSON: {exc}") from None


def read_last_tag_from_version_file(path: Path) -> str | None:
    """Extract LAST_TAG from version.py"""
    try:
        text = path.read_text(encoding="utf8")
        m = re.search(r"LAST_TAG\s*=\s*['\"]([^'\"]+)['\"]", text)
        return m.group(1) if m else None
    except Exception:
        return None


def extract_version(tag: str) -> str:
    """Convert git tag (e.g. v2.12.0) to PCM version (e.g. 2.12.0)"""
    return tag.lstrip("v")


def _wanted(path: Path, tree: Path) -> bool:
    """Check if a file should be included in the archive"""
    parts = path.relative_to(tree).parts
    return not (SKIP_DIRS.intersection(parts) or path.suffix in SKIP_SUFFIXES)


def collect(root: Path) -> list[tuple[str, Path]]:
    """Every (archive name, source file) that goes into the package, sorted by archive name."""
    entries: dict[str, Path] = {}
    for name in ROOT_FILES:
        source = root / name
        if not source.is_file():
            raise BuildError(f"missing {name} in {root}")
        entries[name] = source
    for tree_name in TREES:
        tree = root / tree_name
        if not tree.is_dir():
            if tree_name in REQUIRED_TREES:
                raise BuildError(f"missing {tree_name}/ in {root}")
            continue
        for path in tree.rglob("*"):
            if path.is_file() and _wanted(path, tree):
                entries[f"{tree_name}/{path.relative_to(tree).as_posix()}"] = path
    return sorted(entries.items())


def check(root: Path) -> dict:
    """Validate the manifests against each other and the files; return the parsed metadata."""
    metadata = _load_json(root / "metadata.json")
    manifest = _load_json(root / "plugins" / "plugin.json")
    if metadata.get("identifier") != manifest.get("identifier"):
        raise BuildError(
            f"identifier differs: metadata.json has {metadata.get('identifier')!r}, "
            f"plugins/plugin.json has {manifest.get('identifier')!r}"
        )
    if not metadata.get("versions"):
        raise BuildError("metadata.json has no versions")
    for action in manifest.get("actions", []):
        entrypoint = action.get("entrypoint")
        if not entrypoint or not (root / "plugins" / entrypoint).is_file():
            raise BuildError(f"action {action.get('identifier')!r}: entrypoint {entrypoint!r} not found in plugins/")
    is_python = manifest.get("runtime", {}).get("type") == "python"
    if is_python and not (root / "plugins" / "requirements.txt").is_file():
        raise BuildError("plugins/requirements.txt is missing")
    return metadata


def package_name(metadata: dict, version: str | None = None) -> str:
    """Generate the package zip filename"""
    return f"{metadata['identifier']}-{version or metadata['versions'][0]['version']}-ipc-pcm.zip"


def build(root: Path, out_dir: Path, version: str | None = None) -> Path:
    """Build the PCM package zip. The archive is byte-for-byte reproducible."""
    metadata = check(root)
    entries = collect(root)
    out_dir.mkdir(parents=True, exist_ok=True)
    target = out_dir / package_name(metadata, version)
    partial = target.with_name(target.name + ".part")
    try:
        with zipfile.ZipFile(partial, "w", zipfile.ZIP_DEFLATED, compresslevel=9) as archive:
            for arcname, source in entries:
                info = zipfile.ZipInfo(arcname, FIXED_TIME)
                info.compress_type = zipfile.ZIP_DEFLATED
                info.create_system = 3  # ZipInfo defaults to 0 on Windows
                info.external_attr = 0o644 << 16
                archive.writestr(info, source.read_bytes())
        verify(partial)
        partial.replace(target)
    finally:
        partial.unlink(missing_ok=True)
    return target


def verify(package: Path) -> None:
    """Re-open the finished zip and confirm it has the layout KiCad's PCM expects."""
    with zipfile.ZipFile(package) as archive:
        bad = archive.testzip()
        if bad:
            raise BuildError(f"corrupt entry in {package.name}: {bad}")
        names = archive.namelist()
        for name in names:
            top = name.split("/", 1)[0]
            if name.startswith("/") or ".." in name.split("/") or "\\" in name:
                raise BuildError(f"unsafe path in archive: {name!r}")
            if top not in ROOT_FILES and top not in TREES:
                raise BuildError(f"unexpected entry outside the package layout: {name}")
            if SKIP_DIRS.intersection(name.split("/")) or name.endswith(tuple(SKIP_SUFFIXES)):
                raise BuildError(f"cache file in archive: {name}")
        for required in (*ROOT_FILES, "plugins/plugin.json"):
            if required not in names:
                raise BuildError(f"{required} missing from archive")
        metadata = json.loads(archive.read("metadata.json"))
        manifest = json.loads(archive.read("plugins/plugin.json"))
        if metadata.get("identifier") != manifest.get("identifier"):
            raise BuildError("identifier differs between metadata.json and plugin.json in the archive")
        for action in manifest.get("actions", []):
            if f"plugins/{action['entrypoint']}" not in names:
                raise BuildError(f"entrypoint {action['entrypoint']} missing from archive")


def describe(package: Path) -> str:
    """Sizes and hash for a PCM repository entry (download_* / install_size fields)."""
    data = package.read_bytes()
    with zipfile.ZipFile(package) as archive:
        install_size = sum(info.file_size for info in archive.infolist())
    return "\n".join(
        [
            f"Package         : {package}",
            f"download_sha256 : {hashlib.sha256(data).hexdigest()}",
            f"download_size   : {len(data)}",
            f"install_size    : {install_size}",
        ]
    )


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Build the KiCad PCM plugin package zip for InteractiveHtmlBom IPC.")
    parser.add_argument("--list", action="store_true", help="list the files that would be packaged and exit")
    args = parser.parse_args(argv)
    root = ROOT.resolve()

    try:
        # Read version from version.py
        version_file = root / "InteractiveHtmlBom" / "version.py"
        last_tag = read_last_tag_from_version_file(version_file)
        if not last_tag:
            raise BuildError(f"Could not read LAST_TAG from {version_file}")

        version = extract_version(last_tag)
        print(f"Building version: {version} (from {last_tag})")

        # Prepare package in temporary directory
        with tempfile.TemporaryDirectory() as tmpdir:
            pkg_root = Path(tmpdir)

            # Copy InteractiveHtmlBom/ to plugins/
            src_root = root / "InteractiveHtmlBom"

            def _ignore(dir, names):
                ignored = set()
                for name in list(names):
                    if name == "__pycache__" or name.endswith((".ini", ".pyc", ".pyo")):
                        ignored.add(name)
                    elif dir == str(src_root) and name in DEV_CLUTTER_NAMES:
                        ignored.add(name)
                return ignored

            shutil.copytree(src_root, pkg_root / "plugins", ignore=_ignore)

            # Copy LICENSE
            shutil.copy2(root / "LICENSE", pkg_root / "LICENSE")

            # Listing icon for the PCM repository/"Install from file" UI
            # (final-review #22; the plan asked for it and it was missing).
            icon_source = src_root / "icons" / "ibom-light-48.png"
            if icon_source.is_file():
                resources_dir = pkg_root / "resources"
                resources_dir.mkdir(parents=True, exist_ok=True)
                shutil.copy2(icon_source, resources_dir / "icon.png")

            # Load metadata template, update version, and save
            metadata_template = _load_json(root / "pcm" / "metadata_ipc.json")
            metadata_template["versions"][0]["version"] = version
            (pkg_root / "metadata.json").write_text(
                json.dumps(metadata_template, indent=2, ensure_ascii=False),
                encoding="utf-8"
            )

            if args.list:
                # List what would be packaged
                entries = collect(pkg_root)
                for arcname, _ in entries:
                    print(arcname)
                return 0

            # Build the actual package
            out_dir = (root / "releases" / "ipc").resolve()
            package = build(pkg_root, out_dir, version)
            print(describe(package))

        return 0
    except BuildError as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 1
    except Exception as e:
        print(f"error: {e}", file=sys.stderr)
        import traceback
        traceback.print_exc()
        return 1


if __name__ == "__main__":
    sys.exit(main())
