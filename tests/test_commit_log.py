import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

TOOLS = Path(__file__).resolve().parents[1] / "tools"
sys.path.insert(0, str(TOOLS))

import commit_log  # noqa: E402

HAVE_GIT = shutil.which("git") is not None


def run(repo, *args):
    subprocess.run(["git", *args], cwd=repo, check=True, capture_output=True, text=True)


def commit(repo, message, *extra):
    run(repo, "add", "-A")
    run(repo, "-c", "user.name=Tester", "-c", "user.email=t@example.com", "commit", "-q", *extra,
        "-m", message)


@unittest.skipUnless(HAVE_GIT, "git not available")
class CommitLogTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.repo = Path(self.tmp.name)
        run(self.repo, "init", "-q")
        (self.repo / "a.txt").write_text("one\ntwo\n")
        (self.repo / "b.txt").write_text("keep\n" * 20)
        commit(self.repo, "first commit\n\nbody line explaining the first commit")
        (self.repo / "a.txt").write_text("one\ntwo\nthree\n")
        run(self.repo, "mv", "b.txt", "renamed.txt")
        (self.repo / "c.txt").write_text("new\n")
        commit(self.repo, "second commit")
        run(self.repo, "rm", "-q", "c.txt")
        commit(self.repo, "third commit removes a file")
        commit(self.repo, "empty commit", "--allow-empty")

    def tearDown(self):
        self.tmp.cleanup()

    def test_collects_every_commit_newest_first(self):
        commits = commit_log.collect(self.repo)
        self.assertEqual([c["subject"] for c in commits],
                         ["empty commit", "third commit removes a file", "second commit",
                          "first commit"])
        self.assertIn("body line explaining", commits[-1]["body"])

    def test_file_changes_are_classified(self):
        by = {c["subject"]: {f["path"]: f for f in c["files"]} for c in commit_log.collect(self.repo)}
        self.assertEqual({k: v["code"] for k, v in by["first commit"].items()},
                         {"a.txt": "A", "b.txt": "A"})
        second = by["second commit"]
        self.assertEqual(second["a.txt"]["code"], "M")
        self.assertEqual((second["a.txt"]["add"], second["a.txt"]["rem"]), (1, 0))
        self.assertEqual(second["c.txt"]["code"], "A")
        self.assertEqual(second["renamed.txt"]["code"], "R")
        self.assertEqual(second["renamed.txt"]["old"], "b.txt")
        self.assertEqual(by["third commit removes a file"]["c.txt"]["code"], "D")
        self.assertEqual(by["empty commit"], {})

    def test_render_mentions_everything(self):
        text = commit_log.render(commit_log.collect(self.repo), generated="2026-01-01 00:00")
        for needle in ("4 commit(s)", "first commit", "third commit removes a file", "`a.txt`",
                       "`b.txt` -> `renamed.txt`", "deleted", "renamed", "No file changes"):
            self.assertIn(needle, text)
        self.assertNotIn("Full diff", text)          # patches are opt-in

    def test_patches_are_opt_in(self):
        text = commit_log.render(commit_log.collect(self.repo, patches=True))
        self.assertIn("Full diff", text)
        self.assertIn("+three", text)

    def test_write_is_idempotent_and_goes_to_private_dir(self):
        out = commit_log.write(self.repo)
        self.assertEqual(out, self.repo / ".private" / "commit_log.md")
        first = out.read_text(encoding="utf-8")
        commit_log.write(self.repo)
        body = lambda s: s.split("\n", 4)[4]          # ignore the generated-at line
        self.assertEqual(body(first), body(out.read_text(encoding="utf-8")))
        self.assertEqual(first.count("## #"), 4)

    def test_hook_refreshes_the_log_after_a_real_commit(self):
        (self.repo / "tools").mkdir()
        shutil.copy(TOOLS / "commit_log.py", self.repo / "tools" / "commit_log.py")
        commit(self.repo, "add tooling")
        commit_log.install_hook(self.repo)
        commit_log.install_hook(self.repo)           # installing twice is fine
        (self.repo / "x.txt").write_text("x\n")
        commit(self.repo, "commit that triggers the hook")
        log = (self.repo / ".private" / "commit_log.md").read_text(encoding="utf-8")
        self.assertIn("commit that triggers the hook", log)
        self.assertIn("6 commit(s)", log)

    def test_existing_foreign_hook_is_never_overwritten(self):
        hook = self.repo / ".git" / "hooks" / "post-commit"
        hook.parent.mkdir(exist_ok=True)
        hook.write_text("#!/bin/sh\necho mine\n")
        with self.assertRaises(RuntimeError):
            commit_log.install_hook(self.repo)
        self.assertIn("echo mine", hook.read_text())


if __name__ == "__main__":
    unittest.main()
