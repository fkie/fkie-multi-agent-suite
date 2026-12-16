from __future__ import annotations

import argparse
import json
import os
import re
import subprocess
import sys
import xml.etree.ElementTree as ET
from collections.abc import Sequence
from datetime import datetime
from typing import cast

# packages that collect all repository changes (prefixed with the package name)
ALL_CHANGES_PACKAGES = {"fkie_mas_gui"}

# tags that look like a version: 1.2.3 / v1.2.3 / v1.2 / 1.2.3-rc1
VERSION_TAG_RE = re.compile(r"^v?\d+(\.\d+)+([.\-+~][0-9A-Za-z.\-]+)?$")

RECORD_SEP = "\x1e"
FIELD_SEP = "\x1f"

# file with the MIN_VERSION_DAEMON constant of the GUI (relative to the daemon package directory)
GUI_MIN_VERSION_FILE = "../fkie_mas_gui/src/renderer/settings/definitions.ts"

# matches: MIN_VERSION_DAEMON = "5.13.0"
MIN_VERSION_RE = re.compile(r'(MIN_VERSION_DAEMON\s*=\s*)"[^"]*"')


class Arguments(argparse.Namespace):
    """Typed command line arguments."""

    package_path: str = ""
    version_part: str = "patch"


# --------------------------------------------------------------------------
# git helpers
# --------------------------------------------------------------------------
def run_git(args: Sequence[str], cwd: str | None = None, check: bool = True) -> str | None:
    """Run a git command and return stdout (or None on error)."""
    try:
        result = subprocess.run(
            ["git", *args],
            cwd=cwd,
            capture_output=True,
            text=True,
            encoding="utf-8",
            errors="replace",
            check=False,
        )
    except OSError as err:
        # git executable missing or cwd invalid
        if check:
            print(f"git {' '.join(args)} failed: {err}")
        return None

    if result.returncode != 0:
        if check:
            print(f"git {' '.join(args)} failed:", (result.stderr or result.stdout).strip())
        return None
    return result.stdout.strip()


def get_repo_root() -> str | None:
    """Return the git repository root."""
    return run_git(["rev-parse", "--show-toplevel"])


def git_pull(repo_root: str) -> None:
    """Try to pull, but never abort the bump if it fails."""
    if run_git(["pull", "--ff-only"], cwd=repo_root, check=False) is None:
        print("Warning: 'git pull' failed or not possible, continuing with local state.")


def get_last_version_tag(repo_root: str) -> str | None:
    """Return the most recent tag reachable from HEAD that looks like a version."""
    out = run_git(["tag", "--merged", "HEAD", "--sort=-creatordate"], cwd=repo_root, check=False)
    if not out:
        print("No tags found, using complete history.")
        return None

    for tag in out.splitlines():
        tag = tag.strip()
        if tag and VERSION_TAG_RE.match(tag):
            print(f"Last version tag: {tag}")
            return tag

    print("No version-like tag found, using complete history.")
    return None


def get_package_dirs(repo_root: str) -> dict[str, str]:
    """Map repository-relative package directories to package names."""
    packages: dict[str, str] = {}
    out = run_git(["ls-files", "*package.xml"], cwd=repo_root, check=False)
    if not out:
        return packages

    for path in out.splitlines():
        path = path.strip()
        if not path:
            continue
        rel_dir = os.path.dirname(path)
        name = os.path.basename(rel_dir) or "root"
        try:
            root: ET.Element = ET.parse(os.path.join(repo_root, path)).getroot()
            name_tag = root.find("name")
            if name_tag is not None and name_tag.text:
                name = name_tag.text.strip()
        except (ET.ParseError, OSError):
            # keep the directory name as fallback
            pass
        packages[rel_dir] = name
    return packages


def package_for_file(file_path: str, package_dirs: dict[str, str]) -> str | None:
    """Return the package name owning the given file (longest matching path)."""
    best_dir: str | None = None
    for pkg_dir in package_dirs:
        if pkg_dir == "" or file_path == pkg_dir or file_path.startswith(pkg_dir + "/"):
            if best_dir is None or len(pkg_dir) > len(best_dir):
                best_dir = pkg_dir
    return package_dirs[best_dir] if best_dir is not None else None


def is_ignored_subject(subject: str) -> bool:
    """Filter out release housekeeping commits."""
    lower = subject.lower()
    return lower in ("prepare for release", "bump version") or lower.startswith("merge branch")


def collect_package_changes(since_ref: str | None, repo_root: str, rel_path: str) -> list[str]:
    """Unique commit subjects since 'since_ref' limited to the package path."""
    git_args = ["log", "--no-merges", "--pretty=format:%s"]
    if since_ref:
        git_args.append(f"{since_ref}..HEAD")
    git_args += ["--", rel_path.replace(os.sep, "/")]

    log = run_git(git_args, cwd=repo_root)
    if not log:
        return []

    changes: list[str] = []
    seen: set[str] = set()
    for line in log.splitlines():
        msg = line.strip()
        if not msg or is_ignored_subject(msg):
            continue
        if msg not in seen:
            seen.add(msg)
            changes.append(msg)
    return changes


def collect_all_changes(
    since_ref: str | None,
    repo_root: str,
    package_dirs: dict[str, str],
    skip_name: str | None = None,
) -> list[str]:
    """
    Unique commit subjects since 'since_ref' for the whole repo.
    Entries are prefixed with the affected package names, except for 'skip_name'.
    """
    git_args = [
        "log",
        "--no-merges",
        "--name-only",
        f"--pretty=format:{RECORD_SEP}%s{FIELD_SEP}",
    ]
    if since_ref:
        git_args.append(f"{since_ref}..HEAD")

    log = run_git(git_args, cwd=repo_root)
    if not log:
        return []

    changes: list[str] = []
    seen: set[str] = set()
    for record in log.split(RECORD_SEP):
        if not record.strip():
            continue
        subject, _, files_block = record.partition(FIELD_SEP)
        subject = subject.strip()
        if not subject or is_ignored_subject(subject):
            continue

        names: list[str] = []
        for file_path in files_block.splitlines():
            file_path = file_path.strip()
            if not file_path:
                continue
            name = package_for_file(file_path, package_dirs)
            # own package changes are not marked
            if name and name != skip_name and name not in names:
                names.append(name)

        entry = f"[{', '.join(sorted(names))}] {subject}" if names else subject
        if entry not in seen:
            seen.add(entry)
            changes.append(entry)
    return changes


# --------------------------------------------------------------------------
# file updates
# --------------------------------------------------------------------------
def update_min_version_daemon(new_version: str) -> None:
    """Set MIN_VERSION_DAEMON in the GUI definitions to the new daemon version."""
    if not os.path.exists(GUI_MIN_VERSION_FILE):
        print(f"Warning: {GUI_MIN_VERSION_FILE} not found, MIN_VERSION_DAEMON not updated.")
        return

    with open(GUI_MIN_VERSION_FILE, encoding="utf-8") as gui_file:
        content = gui_file.read()

    # a function as replacement avoids problems with backslashes or digits in the version string
    new_content, count = MIN_VERSION_RE.subn(lambda m: f'{m.group(1)}"{new_version}"', content)
    if count == 0:
        print(f"Warning: MIN_VERSION_DAEMON not found in {GUI_MIN_VERSION_FILE}.")
        return
    if new_content == content:
        print(f"MIN_VERSION_DAEMON is already {new_version}.")
        return

    with open(GUI_MIN_VERSION_FILE, "w", encoding="utf-8") as gui_file:
        _ = gui_file.write(new_content)
    print(f"MIN_VERSION_DAEMON updated to {new_version} in {GUI_MIN_VERSION_FILE}.")


def update_package_json(new_version: str) -> None:
    """Update the version in package.json if it exists, otherwise the GUI constant (daemon only)."""
    package_json_path = "package.json"
    if os.path.exists(package_json_path):
        with open(package_json_path, encoding="utf-8") as json_file:
            data: object = json.load(json_file)

        if not isinstance(data, dict):
            print(f"Warning: {package_json_path} does not contain a JSON object, not updated.")
            return

        package_data = cast("dict[str, object]", data)
        package_data["version"] = new_version

        with open(package_json_path, "w", encoding="utf-8") as json_file:
            json.dump(package_data, json_file, indent=2, separators=(",", ": "))
            _ = json_file.write("\n")

        print(f"Version updated in {package_json_path}.")
        return

    if os.getcwd().endswith("fkie_mas_daemon"):
        update_min_version_daemon(new_version)


def update_changelog_md(new_version: str, changes: list[str]) -> None:
    """Update CHANGELOG.md if it exists."""
    changelog_path = "CHANGELOG.md"
    if not os.path.exists(changelog_path):
        return

    bullet_list = "\n".join(f"- {change}" for change in changes) if changes else "- No changes found"
    changelog_entry = f"## {new_version} - {datetime.now().strftime('%d.%m.%Y')}\n\n{bullet_list}\n\n"

    with open(changelog_path, encoding="utf-8") as changelog_file:
        lines = changelog_file.readlines()

    insert_index = 2 if len(lines) >= 2 else len(lines)
    lines.insert(insert_index, changelog_entry)

    with open(changelog_path, "w", encoding="utf-8") as changelog_file:
        changelog_file.writelines(lines)

    print(f"Entry added to {changelog_path}.")


def update_changelog_rst(new_version: str, changes: list[str]) -> None:
    """Update CHANGELOG.rst if it exists, inserting after the package title block."""
    changelog_path = "CHANGELOG.rst"
    if not os.path.exists(changelog_path):
        return

    title = f"{new_version} ({datetime.now().strftime('%d.%m.%Y')})"
    underline = "-" * len(title)
    bullet_list = "\n".join(f"* {change}" for change in changes) if changes else "* No changes found"
    changelog_entry = f"{title}\n{underline}\n{bullet_list}\n\n"

    with open(changelog_path, encoding="utf-8") as changelog_file:
        lines = changelog_file.readlines()

    insert_index = 0
    if len(lines) >= 4 and lines[3].strip() == "":
        insert_index = 4
    else:
        for i, line in enumerate(lines):
            if line.strip() == "":
                insert_index = i + 1
                break

    lines.insert(insert_index, changelog_entry)

    with open(changelog_path, "w", encoding="utf-8") as changelog_file:
        changelog_file.writelines(lines)

    print(f"Entry added to {changelog_path}.")


# --------------------------------------------------------------------------
# main logic
# --------------------------------------------------------------------------
def bump_version(package_path: str, version_part: str) -> bool:
    """Increase the version in package.xml and update changelog files. Return True on success."""
    original_cwd = os.getcwd()
    abs_package_path = os.path.abspath(package_path)

    if not os.path.isdir(abs_package_path):
        print(f"Package path not found: {abs_package_path}")
        return False

    repo_root = get_repo_root()
    if not repo_root:
        print("Not inside a git repository.")
        return False

    rel_package_path = os.path.relpath(abs_package_path, repo_root)
    git_pull(repo_root)

    since_ref = get_last_version_tag(repo_root)
    package_dirs = get_package_dirs(repo_root)

    os.chdir(abs_package_path)
    try:
        try:
            tree = ET.parse("package.xml")
        except (ET.ParseError, OSError) as err:
            print(f"Cannot read package.xml: {err}")
            return False

        root: ET.Element = tree.getroot()
        version_tag = root.find("version")
        name_tag = root.find("name")
        if version_tag is None or not version_tag.text:
            print("No <version> tag found.")
            return False

        current_version = version_tag.text.strip()
        package_name = (
            name_tag.text.strip() if name_tag is not None and name_tag.text else os.path.basename(abs_package_path)
        )
        print(f"Package: {package_name}, current version: {current_version}")

        try:
            parts = [int(part) for part in current_version.split(".")]
        except ValueError:
            print("Error parsing the version.")
            return False
        if len(parts) != 3:
            print("Error parsing the version: expected format MAJOR.MINOR.PATCH.")
            return False
        major, minor, patch = parts

        if version_part == "major":
            major, minor, patch = major + 1, 0, 0
        elif version_part == "minor":
            minor, patch = minor + 1, 0
        else:
            patch += 1

        if package_name in ALL_CHANGES_PACKAGES:
            changes = collect_all_changes(since_ref, repo_root, package_dirs, skip_name=package_name)
            print(f"Collected {len(changes)} repository-wide changes.")
        else:
            changes = collect_package_changes(since_ref, repo_root, rel_package_path)
            print(f"Collected {len(changes)} changes for {package_name}.")

        new_version = f"{major}.{minor}.{patch}"
        version_tag.text = new_version
        print(f"New version: {new_version}")

        tree.write("package.xml", encoding="utf-8", xml_declaration=True)
        with open("package.xml", "a", encoding="utf-8") as xml_file:
            _ = xml_file.write("\n")
        print("Version updated in package.xml.")

        update_package_json(new_version)
        update_changelog_md(new_version, changes)
        update_changelog_rst(new_version, changes)
        return True

    finally:
        os.chdir(original_cwd)


def main() -> int:
    """Parse the command line and run the version bump."""
    parser = argparse.ArgumentParser(description="Bump the version of a ROS package and update changelog files.")
    _ = parser.add_argument("package_path", type=str, help="Path to the package")
    _ = parser.add_argument(
        "version_part",
        type=str,
        choices=["major", "minor", "patch"],
        help="Part of the version to increase: 'major', 'minor', or 'patch'",
    )

    namespace = parser.parse_args(namespace=Arguments())
    return 0 if bump_version(namespace.package_path, namespace.version_part) else 1


if __name__ == "__main__":
    sys.exit(main())
