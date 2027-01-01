"""Simulate GitHub releases with real bundles and no write credentials."""
import hashlib
import os
from pathlib import Path
import shutil
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ci"))
import publish


class Publication(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.addCleanup(os.chdir, Path.cwd())
        os.chdir(temp.name)
        self.sha = "a" * 40
        self.head = self.sha
        self.tags = {}
        self.releases = []
        self.uploads = 0
        self.corrupt_upload = False
        self.bundle = Path("release")
        self.bundle.mkdir()
        Path("library.properties").write_text("version=0.4.0\n")
        Path("LICENSE").write_text("MIT\n")
        shutil.copy("LICENSE", self.bundle)
        (self.bundle / "REVISION").write_text(self.sha + "\n")
        with (self.bundle / "SHA256SUMS").open("w") as sums:
            for name in sorted(publish.expected("0.4.0")):
                data = name.encode()
                (self.bundle / name).write_bytes(data)
                print(hashlib.sha256(data).hexdigest(), name, sep="  ", file=sums)
        env = dict(GITHUB_SHA=self.sha, GITHUB_REPOSITORY="owner/repo", GITHUB_RUN_ID="101",
                   GITHUB_RUN_NUMBER="42", GITHUB_STEP_SUMMARY="summary")
        for change in (patch.dict(os.environ, env), patch.object(publish, "api", self.api),
                       patch.object(publish, "gh", self.gh)):
            change.start()
            self.addCleanup(change.stop)

    def api(self, path, method="GET", **fields):
        if path == "git/ref/heads/main":
            return {"object": {"sha": self.head}}
        if path == "git/matching-refs/tags/v0.4.0":
            return [{"ref": f"refs/tags/{tag}", "object": {"sha": sha}}
                    for tag, sha in self.tags.items()]
        if path.startswith("git/ref/tags/"):
            return {"object": {"sha": self.tags[path.split("/")[-1]]}}
        if path == "releases?per_page=100":
            return self.releases
        if path == "releases" and method == "POST":
            self.assertTrue(fields["draft"])
            self.assertEqual(fields["target_commitish"], self.sha)
            self.releases.append(dict(fields, id=1, author={"login": "github-actions[bot]"}))
            return self.releases[0]
        self.assertEqual(path, "releases/1")
        draft = self.releases[0]
        if method == "PATCH" and "target_commitish" in fields:
            self.assertTrue(draft["draft"])
            self.assertEqual(fields["target_commitish"], self.head)
            draft.update(fields)
        elif method == "PATCH":
            self.assertEqual(fields, {"draft": False, "make_latest": "true"})
            self.assertNotIn(draft["tag_name"], self.tags)
            self.tags[draft["tag_name"]] = self.sha
            draft.update(fields)
        return draft

    def gh(self, command, action, tag, flag, *args):
        self.assertEqual(command, "release")
        release = self.releases[0]
        self.assertEqual(tag, release["tag_name"])
        if action == "upload":
            self.assertTrue(release["draft"])
            self.uploads += 1
            shutil.copytree(self.bundle, "remote", dirs_exist_ok=True)
            self.assertEqual(len(args), 13)
            release["assets"] = [{"name": Path(p).name,
                                  "digest": "sha256:" + hashlib.sha256(Path(p).read_bytes()).hexdigest()}
                                 for p in args]
            if self.corrupt_upload:
                release["assets"][0]["digest"] = "incorrect"
        else:
            self.assertEqual(action, "download")
            self.assertFalse(release["draft"])
            shutil.copytree("remote", args[0], dirs_exist_ok=True)

    def test_first_release_and_retry(self):
        publish.main()
        self.assertEqual(self.tags, {"v0.4.0": self.sha})
        publish.main()
        self.assertEqual(self.uploads, 1)
        self.assertIn("/releases/tag/v0.4.0", Path("summary").read_text())

    def test_next_build_and_retry(self):
        self.tags["v0.4.0"] = "b" * 40
        publish.main()
        publish.main()
        self.assertEqual(self.tags, {"v0.4.0": "b" * 40, "v0.4.0+build.42": self.sha})
        self.assertEqual(self.uploads, 1)

    def test_superseded(self):
        self.head = "b" * 40
        publish.main()
        self.assertFalse(self.releases)

    def test_conflicting_build_tag(self):
        self.tags = {"v0.4.0": "b" * 40, "v0.4.0+build.42": "c" * 40}
        with self.assertRaisesRegex(ValueError, "Conflicting"):
            publish.main()
        self.assertFalse(self.releases)

    def test_bad_upload_stays_private_and_can_resume(self):
        self.corrupt_upload = True
        with self.assertRaisesRegex(ValueError, "Draft metadata"):
            publish.main()
        self.assertFalse(self.tags)
        self.corrupt_upload = False
        publish.main()
        self.assertEqual(len(self.releases), 1)
        self.assertEqual(self.tags, {"v0.4.0": self.sha})

    def test_new_commit_can_recover_an_abandoned_draft(self):
        self.corrupt_upload = True
        with self.assertRaisesRegex(ValueError, "Draft metadata"):
            publish.main()
        self.corrupt_upload = False
        self.sha = self.head = "b" * 40
        (self.bundle / "REVISION").write_text(self.sha + "\n")
        os.environ.update(GITHUB_SHA=self.sha, GITHUB_RUN_ID="102", GITHUB_RUN_NUMBER="43")
        publish.main()
        self.assertEqual(len(self.releases), 1)
        self.assertEqual(self.tags, {"v0.4.0": self.sha})
        self.assertEqual(self.releases[0]["target_commitish"], self.sha)
        self.assertIn("runs/102", self.releases[0]["body"])

    def test_foreign_draft(self):
        self.releases.append(dict(tag_name="v0.4.0", target_commitish="main", draft=True,
                                  author={"login": "maintainer"}))
        with self.assertRaisesRegex(ValueError, "Unrelated"):
            publish.main()
        self.assertEqual(self.uploads, 0)

    def test_incorrect_revision(self):
        (self.bundle / "REVISION").write_text("different")
        with self.assertRaisesRegex(ValueError, "revision"):
            publish.main()
        self.assertFalse(self.releases)

    def test_corrupt_download_never_overwrites(self):
        publish.main()
        (Path("remote") / "signalk-atoms3r-0.4.0.bin").write_bytes(b"changed")
        with self.assertRaisesRegex(ValueError, "checksum"):
            publish.main()
        self.assertEqual(self.uploads, 1)


if __name__ == "__main__":
    unittest.main()
