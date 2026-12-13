#!/usr/bin/env python3
"""
Git snapshot of what gets uploaded to the Pi, so a recording can name the exact code it ran.

Every upload saves the working tree (uncommitted and new files included) as a commit under
refs/pi-uploads/ without touching the branch, index or working tree, and writes a
build_info.json that the flight logger copies into each .flog header. These refs are local
only: a fresh clone does not have them.
"""

import io
import os
import sys
import json
import time
import tarfile
import tempfile
import subprocess
from pathlib import Path
from typing import Any, Dict, Iterable, Optional, Tuple

ROOT_DIR = Path(__file__).resolve().parent.parent
PI4_DIR = ROOT_DIR / "2_pi4"
if str(PI4_DIR) not in sys.path:
    sys.path.insert(0, str(PI4_DIR))

from flog_logger import file_digest  # noqa: E402  (same hash on both ends)

REF_PREFIX = "refs/pi-uploads/"
# Taken from the working tree; everything else in the snapshot is as in HEAD
SNAPSHOT_PATHS = (
    "2_pi4",
    "brain",
    "5_webots/simulation/my_project/controllers/tof_path_planner/cpp",
    "5_webots/optimization/ga_planner_optimizer/best_planner_genome.json",
)


def _git(root: Path, *args: str, env: Optional[Dict[str, str]] = None) -> str:
    res = subprocess.run(["git", *args], cwd=str(root), env=env, capture_output=True, text=True, timeout=60)
    if res.returncode != 0:
        raise RuntimeError(f"git {args[0]} failed: {res.stderr.strip()}")
    return res.stdout.strip()


def create_snapshot(root: Path = ROOT_DIR, paths: Iterable[str] = SNAPSHOT_PATHS) -> Dict[str, Any]:
    """Saves the working tree as a commit under REF_PREFIX and returns its id, HEAD and dirty state."""
    root = Path(root)
    head = _git(root, "rev-parse", "HEAD")
    with tempfile.TemporaryDirectory() as tmp:
        env = dict(os.environ, GIT_INDEX_FILE=os.path.join(tmp, "index"))  # the user's index stays as it is
        _git(root, "read-tree", "HEAD", env=env)
        present = [p for p in paths if (root / p).exists()]
        if present:
            _git(root, "add", "-A", "--", *present, env=env)
        tree = _git(root, "write-tree", env=env)

    dirty = tree != _git(root, "rev-parse", "HEAD^{tree}")
    commit = "" if dirty else head
    if dirty:
        saved = _git(root, "for-each-ref", "--format=%(objectname) %(tree) %(parent)", REF_PREFIX)
        for line in saved.splitlines():
            parts = line.split()
            if len(parts) == 3 and parts[1] == tree and parts[2] == head:
                commit = parts[0]  # same code uploaded before
                break
    if not commit:
        message = f"Pi upload {time.strftime('%Y-%m-%d %H:%M:%S')}"
        commit = _git(root, "commit-tree", tree, "-p", head, "-m", message)
    _git(root, "update-ref", REF_PREFIX + commit[:12], commit)
    return {"snapshot": commit[:12], "head": head[:9], "dirty": dirty}


def write_build_info(out_path: str, uploaded: Iterable[Tuple[str, str]], root: Path = ROOT_DIR) -> Dict[str, Any]:
    """
    Writes build_info.json for an upload. `uploaded` is (path on the Pi, local file) pairs.
    Never fails the upload: without a snapshot the file says why.
    """
    try:
        info = create_snapshot(root)
    except Exception as e:
        info = {"snapshot": None, "error": str(e)}
    info["uploaded_at"] = time.strftime("%Y-%m-%dT%H:%M:%S")
    info["files"] = {rel: file_digest(local) for rel, local in uploaded}
    with open(out_path, "w", encoding="utf-8") as f:
        json.dump(info, f, indent=1)
    return info


def extract_snapshot(snapshot: str, dest: str, root: Path = ROOT_DIR, paths: Tuple[str, ...] = ("brain",)) -> bool:
    """Unpacks the snapshot's `paths` into dest. False if this clone does not have it."""
    try:
        res = subprocess.run(
            ["git", "archive", "--format=tar", snapshot, "--", *paths],
            cwd=str(root), capture_output=True, timeout=60,
        )
        if res.returncode != 0:
            return False
        with tarfile.open(fileobj=io.BytesIO(res.stdout)) as tar:
            if hasattr(tarfile, "data_filter"):
                tar.extractall(dest, filter="data")
            else:
                tar.extractall(dest)
        return True
    except Exception:
        return False


if __name__ == "__main__":
    print(json.dumps(create_snapshot(), indent=2))
