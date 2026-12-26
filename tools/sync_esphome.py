#!/usr/bin/env python3
"""Update the components copied from ESPHome pull requests (components/VENDORED.md).

For every row of the table, the change between the recorded commit and the current
pull request head is merged into the local copy, file by file (a three-way merge), so
local edits and local-only additions survive. A component with a conflict is left
untouched and keeps its recorded commit. With --markers it is written with conflict
markers instead, to resolve by hand.

    python tools/sync_esphome.py --check   # list what moved, change nothing
    python tools/sync_esphome.py           # merge and record the new commits
    python tools/sync_esphome.py --test    # then validate and compile what changed
    python tools/sync_esphome.py --markers # write conflicting files with markers

A pull request that adds or splits a component is not detected: add its row by hand.
Every run without --check also rewrites tflite_external_components.yaml from the table.
"""

import argparse
from concurrent.futures import ThreadPoolExecutor
import datetime as dt
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile

ROOT = Path(__file__).resolve().parent.parent
COMPONENTS = ROOT / "components"
VENDORED = COMPONENTS / "VENDORED.md"
EXTERNAL = ROOT / "tflite_external_components.yaml"
UPSTREAM = "https://github.com/esphome/esphome.git"
# Outside the repository: a synced folder such as Dropbox locks files during builds.
CACHE = Path(tempfile.gettempdir()) / "esphome_ai_sync"
ROW = re.compile(
    r"^\| (?P<names>`[^|]+`) \| \[#(?P<pr>\d+)\]\([^)]*\) \| `(?P<sha>[0-9a-f]{12})` \|$",
    re.MULTILINE,
)


def git(*args: str, check: bool = True) -> subprocess.CompletedProcess[bytes]:
    """Run git in the cache repository."""
    return subprocess.run(
        ["git", "-C", str(CACHE / "esphome.git"), *args],
        check=check,
        capture_output=True,
    )


def fetch(rows: list[re.Match[str]]) -> None:
    """Fetch every recorded commit and every pull request head, without history."""
    repo = CACHE / "esphome.git"
    if not repo.is_dir():
        repo.mkdir(parents=True)
        git("init", "--quiet", "--bare")
    refs = [row["sha"] for row in rows]
    # A short hash cannot be fetched, so only ask for the ones that are missing, by their full hash.
    missing = [
        sha
        for sha in refs
        if git("cat-file", "-e", f"{sha}^{{commit}}", check=False).returncode
    ]
    specs = [f"+pull/{row['pr']}/head:refs/sync/{row['pr']}" for row in rows]
    specs += [full_sha(sha) for sha in missing]
    git("fetch", "--quiet", "--depth=1", UPSTREAM, *specs)


def full_sha(short: str) -> str:
    """Resolve a recorded 12 character hash with the GitHub CLI."""
    result = subprocess.run(
        ["gh", "api", f"repos/esphome/esphome/commits/{short}", "--jq", ".sha"],
        check=True,
        capture_output=True,
        text=True,
    )
    return result.stdout.strip()


def tree(commit: str, component: str) -> dict[str, str]:
    """Map each file of a component at a commit to its blob hash."""
    prefix = f"esphome/components/{component}/"
    listing = git("ls-tree", "-r", commit, "--", prefix).stdout.decode()
    files = {}
    for line in listing.splitlines():
        info, path = line.split("\t", 1)
        files[path.removeprefix(prefix)] = info.split()[2]
    return files


def blob(sha: str) -> bytes:
    """Read one file version from the cache."""
    return git("cat-file", "blob", sha).stdout


def merge(local: bytes, base: bytes, theirs: bytes) -> tuple[bytes, bool]:
    """Three-way merge; return the text and whether it has conflicts."""
    with tempfile.TemporaryDirectory() as folder:
        paths = []
        for name, data in (("local", local), ("base", base), ("theirs", theirs)):
            path = Path(folder) / name
            path.write_bytes(data.replace(b"\r\n", b"\n"))
            paths.append(str(path))
        result = subprocess.run(
            [
                "git",
                "merge-file",
                "-p",
                "-L",
                "local",
                "-L",
                "base",
                "-L",
                "upstream",
                *paths,
            ],
            check=False,
            capture_output=True,
        )
    if not 0 <= result.returncode < 128:
        raise RuntimeError(result.stderr.decode(errors="replace"))
    return result.stdout, result.returncode != 0


def plan(
    component: str, old: str, new: str, markers: bool
) -> tuple[dict[Path, bytes | None], list[str], bool]:
    """Return the files to write (None deletes), the conflicts and whether they block."""
    before, after = tree(old, component), tree(new, component)
    writes: dict[Path, bytes | None] = {}
    conflicts: list[str] = []
    blocked = False
    for name in sorted(before.keys() | after.keys()):
        if before.get(name) == after.get(name):
            continue
        path = COMPONENTS / component / name
        local = path.read_bytes().replace(b"\r\n", b"\n") if path.is_file() else None
        base = blob(before[name]) if name in before else None
        theirs = blob(after[name]) if name in after else None
        if local == theirs:
            continue  # already here
        if local == base:
            writes[path] = theirs
        elif local is None or base is None or theirs is None:
            conflicts.append(
                f"{component}/{name}: added or removed on one side, edited on the other"
            )
            blocked = True
        else:
            text, conflicted = merge(local, base, theirs)
            if conflicted and markers:
                writes[path] = text
                conflicts.append(f"{component}/{name}: resolve the markers in the file")
            elif conflicted:
                blocked = True
                copy = CACHE / "conflicts" / component / name
                copy.parent.mkdir(parents=True, exist_ok=True)
                copy.write_bytes(text)
                conflicts.append(f"{component}/{name}: see {copy}")
            elif text != local:
                writes[path] = text
    return writes, conflicts, blocked


def sync(check: bool, markers: bool) -> tuple[set[str], list[str]]:
    """Merge every moved pull request; return the changed components and the conflicts."""
    document = VENDORED.read_bytes().decode()
    rows = list(ROW.finditer(document))
    if not rows:
        raise SystemExit(f"No table row found in {VENDORED}")
    fetch(rows)
    changed: set[str] = set()
    conflicts: list[str] = []
    updates: list[tuple[str, str]] = []
    for row in rows:
        new = git("rev-parse", f"refs/sync/{row['pr']}").stdout.decode()[:12]
        if new == row["sha"]:
            continue
        writes: dict[Path, bytes | None] = {}
        row_conflicts: list[str] = []
        blocked = False
        touched = []
        for component in re.findall(r"`([^`]+)`", row["names"]):
            files, problems, stop = plan(component, row["sha"], new, markers)
            blocked |= stop
            writes |= files
            row_conflicts += problems
            if files or problems:
                touched.append(component)
        state = (
            "conflict"
            if row_conflicts
            else "changes " + ", ".join(touched)
            if touched
            else "no component change"
        )
        print(f"#{row['pr']} {row['sha']} -> {new}: {state}")
        conflicts += row_conflicts
        if blocked:
            continue
        changed.update(touched)
        updates.append((row.group(0), row.group(0).replace(row["sha"], new)))
        if check:
            continue
        for path, data in writes.items():
            if data is None:
                path.unlink()
            else:
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_bytes(data)
    if updates and not check:
        for old_row, new_row in updates:
            document = document.replace(old_row, new_row)
        today = dt.datetime.now().astimezone().date().isoformat()
        document = re.sub(
            r"updated on \d{4}-\d{2}-\d{2}", f"updated on {today}", document
        )
        VENDORED.write_bytes(document.encode())
    print(
        f"{len(rows)} pull requests, {len(changed)} components changed, {len(conflicts)} conflicts"
    )
    return changed, conflicts


def write_external() -> None:
    """Rewrite tflite_external_components.yaml from the table of VENDORED.md."""
    rows = list(ROW.finditer(VENDORED.read_bytes().decode()))
    copied = {name for row in rows for name in re.findall(r"`([^`]+)`", row["names"])}
    lines = [
        "# `external_components` entries that load the components listed in",
        "# components/VENDORED.md from their ESPHome pull requests, instead of the copies.",
        "# Generated by tools/sync_esphome.py: do not edit by hand.",
        "#",
        "# Usage (top of the config):",
        "#   external_components: !include tflite_external_components.yaml",
        "#",
        "# The pull request heads move, and they do not carry the local changes of",
        "# VENDORED.md, so a build can fail. The configs of this repository use",
        "# tflite_internal_components.yaml.",
        "",
        "# Components of this repository only.",
        "- source: {type: local, path: components}",
        "  components:",
    ]
    lines += [
        f"    - {folder.name}"
        for folder in sorted(COMPONENTS.iterdir())
        if folder.name not in copied and (folder / "__init__.py").is_file()
    ]
    lines += ["", "# One entry per pull request of VENDORED.md."]
    for row in rows:
        names = ", ".join(re.findall(r"`([^`]+)`", row["names"]))
        lines += [
            f"- source: github://pr#{row['pr']}",
            f"  components: [{names}]",
            "  refresh: always",
        ]
    EXTERNAL.write_bytes(("\n".join(lines) + "\n").encode())


def uncommitted() -> set[str]:
    """The components with changes that are not committed yet."""
    status = subprocess.run(
        ["git", "status", "--porcelain", "--untracked-files=all", "--", "components"],
        check=True,
        capture_output=True,
        text=True,
        cwd=ROOT,
    )
    parts = (line[3:].split("/") for line in status.stdout.splitlines())
    return {part[1] for part in parts if len(part) > 2}


def dependants(changed: set[str]) -> set[str]:
    """Add every component that loads or imports a changed one, directly or not."""
    sources = {
        folder.name: "".join(path.read_text("utf-8") for path in folder.glob("*.py"))
        for folder in COMPONENTS.iterdir()
        if folder.is_dir()
    }
    found = set(changed)
    while True:
        more = {
            name
            for name, text in sources.items()
            if name not in found
            and any(re.search(rf"\b{other}\b", text) for other in found)
        }
        if not more:
            return found
        found |= more


def uses(config: Path, components: set[str]) -> bool:
    """Whether a config, or a file next to it that it includes, uses one of the components."""
    text = config.read_text("utf-8")
    for included in re.findall(r"!include\s+([\w./-]+\.yaml)", text):
        path = config.parent / included
        if path.is_file():
            text += path.read_text("utf-8")
    return any(
        re.search(
            rf"^\s*(?:- platform: )?{name}:|platform: {name}\b", text, re.MULTILINE
        )
        for name in components
    )


def esphome(command: str, config: Path) -> tuple[Path, bool, str]:
    """Run one esphome command; return the config, success and the end of the output."""
    env = {
        **os.environ,
        "PYTHONIOENCODING": "utf-8",
        "ESPHOME_DATA_DIR": str(CACHE / "data"),
    }
    result = subprocess.run(
        ["esphome", command, str(config)],
        check=False,
        capture_output=True,
        env=env,
        cwd=ROOT,
    )
    output = (result.stdout + result.stderr).decode(errors="replace").splitlines()
    return config, result.returncode == 0, "\n".join(output[-15:])


def test(changed: set[str]) -> int:
    """Validate the configs and compile the tests that use a changed component."""
    affected = dependants(changed)
    configs = [
        path for path in sorted(ROOT.glob("config*.yaml")) if uses(path, affected)
    ]
    builds = []
    for folder in sorted((ROOT / "tests" / "components").iterdir()):
        files = sorted(folder.glob("test*.yaml")) or sorted(
            folder.glob("esp32-s3.yaml")
        )
        builds += [path for path in files if uses(path, affected)]
    print(f"Testing {len(configs)} configs and {len(builds)} builds")
    # Validation is light and runs in parallel. Each build already uses every core.
    with ThreadPoolExecutor(max_workers=4) as pool:
        results = list(
            pool.map(lambda path: ("config", esphome("config", path)), configs)
        )
    results += [("compile", esphome("compile", path)) for path in builds]
    failures = 0
    for command, (config, passed, output) in results:
        print(
            f"{'ok  ' if passed else 'FAIL'} {command} {config.relative_to(ROOT).as_posix()}"
        )
        if not passed:
            failures += 1
            print(output)
    return failures


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument(
        "--check", action="store_true", help="report only, change nothing"
    )
    parser.add_argument(
        "--markers", action="store_true", help="write conflicts into the files"
    )
    parser.add_argument(
        "--test", action="store_true", help="validate and compile what changed"
    )
    args = parser.parse_args()
    changed, conflicts = sync(args.check, args.markers)
    if not args.check:
        write_external()
    for conflict in conflicts:
        print(f"CONFLICT {conflict}")
    failures = 0
    if args.test and not args.check and not conflicts:
        # Also what an earlier run changed, such as a conflict resolved by hand since.
        changed |= uncommitted()
        if changed:
            failures = test(changed)
    return 1 if conflicts or failures else 0


if __name__ == "__main__":
    sys.exit(main())
