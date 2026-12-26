#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Move the projects that use mx-code to its latest pushed commit, or report where they are.

    update_hosts.py check  [HOST ...]
    update_hosts.py update [HOST ...] [--test]

A host is a repository with source/thirdparty/mx-code, as a submodule or as
copied files. Without HOST, every such repository beside this one is taken,
mx-code-adapters first.

- Nothing is staged or committed in any repository.
- A submodule with uncommitted changes, or with commits the target lacks, is skipped.
- Copied files are replaced only if they equal some earlier mx-code commit.

check exits 1 when a host is behind or needs attention; update, when one was
skipped or failed.
"""
import argparse
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
SUB = "source/thirdparty/mx-code"
FIRST = "mx-code-adapters"


class Skip(Exception):
    """The host is left as it is; the message says why."""


def git(repo, *args, stdin=None):
    p = subprocess.run(["git", "-C", str(repo), *args], input=stdin, capture_output=True)
    if p.returncode:
        raise Skip(f"git {args[0]}: {p.stderr.decode(errors='replace').strip()}")
    return p.stdout


def text(repo, *args, stdin=None):
    return git(repo, *args, stdin=stdin).decode().strip()


def is_ancestor(repo, a, b):
    return subprocess.run(["git", "-C", str(repo), "merge-base", "--is-ancestor", a, b],
                          capture_output=True).returncode == 0


def find_hosts(folder):
    hosts = [p for p in folder.iterdir() if (p / SUB).is_dir() and (p / ".git").exists()]
    return sorted(hosts, key=lambda p: (p.name != FIRST, p.name))


def kind(host):
    # Inside a folder without its own .git, git would act on the host.
    if (host / SUB / ".git").exists():
        return "submodule"
    modules = host / ".gitmodules"
    if modules.is_file() and SUB in modules.read_text():
        raise Skip(f"submodule not checked out: git submodule update --init {SUB}")
    return "copy"


def tree(root, commit):
    """{path: (mode, blob)} of a commit, without its submodules."""
    out = {}
    for entry in git(root, "ls-tree", "-r", "-z", commit).decode().split("\0"):
        if entry:
            meta, path = entry.split("\t", 1)
            mode, what, blob = meta.split()
            if what == "blob":
                out[path] = (mode, blob)
    return out


def blobs(files):
    return {path: blob for path, (_, blob) in files.items()}


def copied(folder):
    """{path: blob} of the copied files as they are on disk, ignored files left out."""
    names = git(folder, "ls-files", "-z", "-c", "-o", "--exclude-standard").decode().split("\0")
    names = sorted({n for n in names if n and (folder / n).is_file()})
    # Absolute: git resolves these from the top of the repository, not from `folder`.
    paths = "".join(f"{folder.resolve() / n}\n" for n in names)
    hashes = text(folder, "hash-object", "--stdin-paths", stdin=paths.encode()).split()
    return dict(zip(names, hashes))


def copied_commit(root, folder, target):
    have = copied(folder)
    for commit in text(root, "rev-list", target).split():
        if blobs(tree(root, commit)) == have:
            return commit
    raise Skip("copied files equal no commit up to the target: local edits, or newer")


def current(root, host, target):
    """(kind, commit) of a host. Raises Skip if it cannot be moved to the target."""
    what, folder = kind(host), host / SUB
    if what == "copy":
        return what, copied_commit(root, folder, target)
    commit = text(folder, "rev-parse", "HEAD")
    if git(folder, "status", "--porcelain"):
        raise Skip(f"submodule at {commit[:7]} has uncommitted changes")
    if not is_ancestor(root, commit, target):
        raise Skip(f"submodule at {commit[:7]} has commits the target lacks")
    return what, commit


def move_submodule(folder, target):
    git(folder, "fetch", "--quiet", "origin")
    git(folder, "merge", "--quiet", "--ff-only", target)
    if text(folder, "rev-parse", "HEAD") != target:
        raise Skip("submodule did not reach the target")


def move_copy(root, folder, old, target):
    before, after = tree(root, old), tree(root, target)
    for path in before.keys() - after.keys():
        (folder / path).unlink()
    for path, (mode, blob) in after.items():
        if before.get(path) != (mode, blob):
            dst = folder / path
            dst.parent.mkdir(parents=True, exist_ok=True)
            dst.write_bytes(git(root, "cat-file", "blob", blob))
            dst.chmod(0o755 if mode == "100755" else 0o644)
    if copied(folder) != blobs(after):
        raise Skip("copied files differ from the target: does the host's .gitignore exclude some?")


def mentions(host, commit):
    """Lines of the host's own files that name a commit, as file:line."""
    p = subprocess.run(["git", "-C", str(host), "grep", "-nI", commit[:7], "--", ".", f":!{SUB}"],
                       capture_output=True, text=True)
    return [":".join(line.split(":", 2)[:2]) for line in p.stdout.splitlines()]


def make_test(host, logs, out):
    log = logs / f"{host.name}.log"
    with log.open("wb") as f:
        ok = subprocess.run(["make", "test"], cwd=host, stdout=f, stderr=subprocess.STDOUT).returncode == 0
    out(f"{'':18} make test {'passed' if ok else 'FAILED'}: {log}")
    return ok


def run(mode, hosts, ref, root=ROOT, test=False, out=print):
    """Returns the exit status."""
    try:
        target = text(root, "rev-parse", "--verify", f"{ref}^{{commit}}")
    except Skip as e:
        out(str(e))
        return 2
    out(f"target {text(root, 'log', '-1', '--format=%h %s', target)}")
    if text(root, "rev-parse", "HEAD") != target or git(root, "status", "--porcelain"):
        out(f"note: this mx-code has work that is not in {ref}; it is not included")
    status, logs = 0, Path(tempfile.mkdtemp(prefix="mx-code-hosts-")) if test else None
    for host in hosts:
        label = f"{host.name:18}"
        try:
            what, old = current(root, host, target)
            behind = int(text(root, "rev-list", "--count", f"{old}..{target}"))
            if behind and mode == "check":
                out(f"{label} {what} {old[:7]}, {behind} behind")
                status = 1
                continue
            if behind:
                if what == "copy":
                    move_copy(root, host / SUB, old, target)
                else:
                    move_submodule(host / SUB, target)
                out(f"{label} {what} {old[:7]} -> {target[:7]}")
                if what == "copy":
                    for place in mentions(host, old):
                        out(f"{'':18} names {old[:7]}: {place}")
            else:
                pending = git(host, "status", "--porcelain", "--", SUB)
                out(f"{label} {what} {old[:7]}, up to date{', not committed' if pending else ''}")
            if test and not make_test(host, logs, out):
                status = 1
        except Skip as e:
            out(f"{label} skipped: {e}")
            status = 1
    return status


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("mode", choices=["check", "update"])
    ap.add_argument("hosts", nargs="*", metavar="HOST",
                    help="path, or name of a folder beside mx-code (default: all that use it)")
    ap.add_argument("--ref", default="origin/main", help="mx-code commit to move to (default: %(default)s)")
    ap.add_argument("--test", action="store_true", help="update: then run `make test` in each host")
    a = ap.parse_args(argv)
    if a.test and a.mode != "update":
        ap.error("--test needs update")
    hosts = []
    for name in a.hosts:
        path = next((p for p in (ROOT.parent / name, Path(name)) if (p / SUB).is_dir()), None)
        if path is None:
            ap.error(f"{name}: no {SUB} there")
        hosts.append(path.resolve())
    hosts = hosts or find_hosts(ROOT.parent)
    if not hosts:
        ap.error(f"no repository in {ROOT.parent} has {SUB}")
    try:
        git(ROOT, "fetch", "--quiet", "origin")
    except Skip as e:
        print(e)
        return 2
    return run(a.mode, hosts, a.ref, test=a.test)


if __name__ == "__main__":
    sys.exit(main())
