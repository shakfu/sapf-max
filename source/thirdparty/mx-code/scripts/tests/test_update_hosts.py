# SPDX-License-Identifier: MIT
"""Tests for scripts/update_hosts.py on clones of this repository, at commits of its history."""
import subprocess
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
import update_hosts as u  # noqa: E402

OLD, NEW = "21314b1", "82e4498"  # NEW adds core/buttons.h


def git(repo, *args):
    return subprocess.run(["git", "-C", str(repo), *args], check=True, capture_output=True, text=True).stdout.strip()


def have_history():
    return subprocess.run(["git", "-C", str(u.ROOT), "cat-file", "-e", OLD], capture_output=True).returncode == 0


pytestmark = pytest.mark.skipif(not have_history(), reason="shallow clone")


def clone(dst, commit):
    subprocess.run(["git", "clone", "-q", "--no-checkout", str(u.ROOT), str(dst)], check=True)
    git(dst, "checkout", "-q", "--detach", commit)


def host(root, name, submodule):
    h = root / name
    h.mkdir()
    git(h, "init", "-q")
    clone(h / u.SUB, OLD)
    if submodule:
        (h / ".gitmodules").write_text(f'[submodule "m"]\n\tpath = {u.SUB}\n')
    else:
        # What a copy has: the files, and no .git.
        (h / u.SUB / ".git").rename(root / f"{name}.git")
    return h


@pytest.fixture
def root(tmp_path):
    clone(tmp_path / "mx-code", NEW)
    return tmp_path


def run(root, mode, *hosts):
    lines = []
    return u.run(mode, hosts, NEW, root=root / "mx-code", out=lines.append), "\n".join(lines)


@pytest.mark.parametrize("submodule", [True, False])
def test_check_then_update(root, submodule):
    h = host(root, "h", submodule)
    status, out = run(root, "check", h)
    assert status == 1 and "3 behind" in out
    assert not (h / u.SUB / "source/projects/mxcode/core/buttons.h").exists()
    status, out = run(root, "update", h)
    assert status == 0 and f"{OLD} -> {NEW}" in out
    assert (h / u.SUB / "source/projects/mxcode/core/buttons.h").is_file()
    status, out = run(root, "check", h)
    assert status == 0 and "up to date" in out
    assert git(h, "diff", "--cached", "--name-only") == ""


@pytest.mark.parametrize("submodule", [True, False])
def test_local_edit_is_kept(root, submodule):
    h = host(root, "h", submodule)
    f = h / u.SUB / "README.md"
    f.write_text("mine")
    status, out = run(root, "update", h)
    assert status == 1 and "skipped" in out
    assert f.read_text() == "mine"


@pytest.mark.parametrize("submodule", [True, False])
def test_extra_file_is_kept(root, submodule):
    h = host(root, "h", submodule)
    f = h / u.SUB / "extra.cpp"
    f.write_text("mine")
    assert run(root, "update", h)[0] == 1
    assert f.read_text() == "mine"


def test_newer_submodule_is_kept(root):
    h = host(root, "h", True)
    out = []
    assert u.run("update", [h], "1956567", root=root / "mx-code", out=out.append) == 1
    assert "commits the target lacks" in out[-1]
    assert git(h / u.SUB, "rev-parse", "--short=7", "HEAD") == OLD


def test_copy_removes_files_gone_from_target(root):
    h = host(root, "h", False)
    assert run(root, "update", h)[0] == 0
    u.move_copy(root / "mx-code", h / u.SUB, NEW, OLD)
    assert not (h / u.SUB / "source/projects/mxcode/core/buttons.h").exists()


def test_ignored_new_file_is_reported(root):
    h = host(root, "h", False)
    (h / ".gitignore").write_text("buttons.h\n")
    status, out = run(root, "update", h)
    assert status == 1 and ".gitignore" in out


def test_one_skipped_host_does_not_stop_the_rest(root):
    a, b = host(root, "a", True), host(root, "b", True)
    (a / u.SUB / "README.md").write_text("mine")
    status, out = run(root, "update", a, b)
    assert status == 1 and "skipped" in out and f"{OLD} -> {NEW}" in out


def test_submodule_not_checked_out(root):
    h = root / "h"
    (h / u.SUB).mkdir(parents=True)
    git(h, "init", "-q")
    (h / ".gitmodules").write_text(f"path = {u.SUB}\n")
    status, out = run(root, "update", h)
    assert status == 1 and "submodule update --init" in out


def test_find_hosts_puts_adapters_first(root):
    for name in ("b", "mx-code-adapters", "a"):
        (root / name / u.SUB).mkdir(parents=True)
        (root / name / ".git").mkdir()
    assert [p.name for p in u.find_hosts(root)] == ["mx-code-adapters", "a", "b"]


@pytest.mark.parametrize("ok", [True, False])
def test_make_test_result(tmp_path, ok):
    (tmp_path / "Makefile").write_text(f"test:\n\t@{'true' if ok else 'false'}\n")
    assert u.make_test(tmp_path, tmp_path, lambda s: None) is ok
