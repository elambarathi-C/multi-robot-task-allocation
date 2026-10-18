"""Write a private, human-readable log of every commit: message, author, date and the files each
commit added, modified, deleted or renamed, with line counts.

    python tools/commit_log.py                 # (re)write .private/commit_log.md
    python tools/commit_log.py --patches       # also include the full diff of every commit
    python tools/commit_log.py --install-hook  # refresh the log automatically after each commit

The log is regenerated from `git log` each time (no duplicates, safe after amend/rebase). It is
written to `.private/`, which is gitignored, and the hook lives in `.git/hooks`, which git never
pushes, so neither leaves this machine through git.
"""
from __future__ import annotations

import argparse
import stat
import subprocess
import sys
from datetime import datetime
from pathlib import Path

DEFAULT_OUT = Path(".private") / "commit_log.md"
FIELD, RECORD = "\x1f", "\x1e"

HOOK = """#!/bin/sh
# Regenerates the private commit log after every commit. Local only; never pushed.
cd "$(git rev-parse --show-toplevel)" || exit 0
(python tools/commit_log.py || python3 tools/commit_log.py) >/dev/null 2>&1 || true
"""


def git(repo: Path, *args: str) -> str:
    out = subprocess.run(["git", *args], cwd=repo, capture_output=True, text=True,
                         encoding="utf-8", errors="replace")
    if out.returncode != 0:
        raise RuntimeError(f"git {' '.join(args)} failed: {out.stderr.strip()}")
    return out.stdout


def collect(repo: Path, patches: bool = False) -> list:
    """Commits newest first: dicts with hash, author, date, subject, body, files, patch."""
    fmt = RECORD + FIELD.join(["%H", "%an", "%ae", "%ad", "%s", "%b"])
    raw = git(repo, "log", "--date=iso", f"--format={fmt}")
    commits = []
    for rec in filter(None, raw.split(RECORD)):
        h, name, email, date, subject, body = (rec.split(FIELD) + [""] * 6)[:6]
        h = h.strip()
        status = {}
        for line in git(repo, "show", "--format=", "--name-status", "-M", h).splitlines():
            parts = line.split("\t")
            if len(parts) >= 2:
                status[parts[-1]] = (parts[0][0], parts[1] if parts[0][0] == "R" else None)
        files = []
        for line in git(repo, "show", "--format=", "--numstat", "-M", h).splitlines():
            parts = line.split("\t")
            if len(parts) < 3:
                continue
            add, rem, path = parts[0], parts[1], parts[-1]
            if "{" in path or " => " in path:       # rename shown as a/{b => c}/d: use name-status
                path = next((p for p, (s, _) in status.items() if s == "R"), path)
            code, old = status.get(path, ("M", None))
            files.append({"path": path, "code": code, "old": old,
                          "add": None if add == "-" else int(add),
                          "rem": None if rem == "-" else int(rem)})
        commits.append({
            "hash": h, "author": f"{name} <{email}>", "date": date.strip(),
            "subject": subject.strip(), "body": body.strip(), "files": files,
            "patch": git(repo, "show", "--format=", "-M", h) if patches else ""})
    return commits


CODES = {"A": "added", "M": "modified", "D": "deleted", "R": "renamed", "C": "copied", "T": "type changed"}


def render(commits: list, generated: str | None = None) -> str:
    stamp = generated or datetime.now().strftime("%Y-%m-%d %H:%M")
    lines = ["# Private commit log", "",
             f"{len(commits)} commit(s), newest first. Generated {stamp} from `git log`; "
             "regenerate with `python tools/commit_log.py`.", ""]
    for i, c in enumerate(commits):
        n = len(commits) - i
        files = c["files"]
        add = sum(f["add"] or 0 for f in files)
        rem = sum(f["rem"] or 0 for f in files)
        lines += ["---", "", f"## #{n} `{c['hash'][:7]}` {c['subject']}", "",
                  f"- **Date:** {c['date']}", f"- **Author:** {c['author']}",
                  f"- **Commit:** `{c['hash']}`",
                  f"- **Changed:** {len(files)} file(s), +{add} / -{rem} lines", ""]
        if c["body"]:
            lines += [c["body"], ""]
        if files:
            lines += ["| Change | File | + | - |", "|---|---|---:|---:|"]
            for f in sorted(files, key=lambda f: f["path"]):
                name = f"`{f['old']}` -> `{f['path']}`" if f["old"] else f"`{f['path']}`"
                plus = "bin" if f["add"] is None else f["add"]
                minus = "bin" if f["rem"] is None else f["rem"]
                lines.append(f"| {CODES.get(f['code'], f['code'])} | {name} | {plus} | {minus} |")
            lines.append("")
        else:
            lines += ["_No file changes (empty commit)._", ""]
        if c["patch"]:
            lines += ["<details><summary>Full diff</summary>", "", "```diff", c["patch"].rstrip(),
                      "```", "", "</details>", ""]
    return "\n".join(lines) + "\n"


def write(repo: Path, out: Path = DEFAULT_OUT, patches: bool = False) -> Path:
    target = out if out.is_absolute() else repo / out
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(render(collect(repo, patches)), encoding="utf-8", newline="\n")
    return target


def install_hook(repo: Path) -> Path:
    hook = Path(git(repo, "rev-parse", "--git-path", "hooks/post-commit").strip())
    if not hook.is_absolute():
        hook = repo / hook
    if hook.exists() and hook.read_text(encoding="utf-8", errors="replace") != HOOK:
        raise RuntimeError(f"{hook} already exists with different content; not overwriting it")
    hook.parent.mkdir(parents=True, exist_ok=True)
    hook.write_text(HOOK, encoding="utf-8", newline="\n")
    hook.chmod(hook.stat().st_mode | stat.S_IXUSR | stat.S_IXGRP | stat.S_IXOTH)
    return hook


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--out", type=Path, default=DEFAULT_OUT, help="output file (default: %(default)s)")
    ap.add_argument("--patches", action="store_true", help="include the full diff of every commit")
    ap.add_argument("--install-hook", action="store_true", help="refresh the log after each commit")
    args = ap.parse_args(argv)
    repo = Path(git(Path.cwd(), "rev-parse", "--show-toplevel").strip())
    if args.install_hook:
        print("installed", install_hook(repo))
    print("wrote", write(repo, args.out, args.patches))
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except RuntimeError as e:
        print(f"error: {e}", file=sys.stderr)
        sys.exit(1)
