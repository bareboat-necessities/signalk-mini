"""Publish the verified bundle from a successful main push using the workflow token."""
import hashlib
import json
import os
from pathlib import Path
import re
import subprocess
import tempfile

from assemble import expected


def gh(*args, data=None):
    return subprocess.check_output(
        ["gh", *args], text=True, input=None if data is None else json.dumps(data)
    ).strip()


def api(path, method="GET", **fields):
    args = ["api", f"repos/{os.environ['GITHUB_REPOSITORY']}/{path}"]
    if fields:
        args += ["--method", method, "--input", "-"]
    return json.loads(gh(*args, data=fields or None))


def verify(folder, version, sha):
    files = set(expected(version))
    names = files | {"LICENSE", "REVISION", "SHA256SUMS"}
    if {p.name for p in folder.iterdir()} != names:
        raise ValueError("Unexpected or missing release files")
    if (folder / "REVISION").read_text().strip() != sha:
        raise ValueError("Release revision mismatch")
    if (folder / "LICENSE").read_bytes() != Path("LICENSE").read_bytes():
        raise ValueError("Release license mismatch")
    digests = {}
    for name in names:
        data = (folder / name).read_bytes()
        if not data:
            raise ValueError(f"Empty file {name}")
        digests[name] = hashlib.sha256(data).hexdigest()
    sums = [f"{digests[name]}  {name}" for name in sorted(files)]
    if (folder / "SHA256SUMS").read_text().splitlines() != sums:
        raise ValueError("Release checksum mismatch")
    return digests


def select_tag(version, sha, run_number):
    base = f"v{version}"
    tags = {ref["ref"].removeprefix("refs/tags/"): ref["object"]["sha"]
            for ref in api(f"git/matching-refs/tags/{base}")}
    # A version bump gets the plain version. Later builds never move it.
    tag = base if tags.get(base, sha) == sha else f"{base}+build.{run_number}"
    if tag in tags and tags[tag] != sha:
        raise ValueError(f"Conflicting tag {tag}")
    return tag, tag in tags


def prepare_draft(tag, sha, url):
    title = f"Signal K Mini {tag}"
    notes = (f"[Installation and checksums]({url}/blob/{sha}/docs/binaries.md) · "
             f"[Build and tests]({url}/actions/runs/{os.environ['GITHUB_RUN_ID']})")
    matches = [r for r in api("releases?per_page=100") if r["tag_name"] == tag]
    if not matches:
        return api("releases", "POST", tag_name=tag, target_commitish=sha, draft=True,
                   name=title, body=notes)

    # A failed first upload can leave the version reserved by a superseded run.
    # Only reclaim an unpublished Actions draft with our exact title and notes.
    draft = matches[0]
    previous = draft["target_commitish"]
    prefix = (f"[Installation and checksums]({url}/blob/{previous}/docs/binaries.md) · "
              f"[Build and tests]({url}/actions/runs/")
    if (len(matches) != 1 or not draft["draft"] or draft["author"]["login"] != "github-actions[bot]"
            or draft["name"] != title or not re.fullmatch(re.escape(prefix) + r"[0-9]+\)", draft["body"] or "")):
        raise ValueError(f"Unrelated release already exists for {tag}")
    if previous != sha or draft["body"] != notes:
        return api(f"releases/{draft['id']}", "PATCH", target_commitish=sha, body=notes)
    return draft


def main():
    sha = os.environ["GITHUB_SHA"]
    run = os.environ["GITHUB_RUN_NUMBER"]
    properties = Path("library.properties").read_text()
    match = re.search(r"^version=(\d+\.\d+\.\d+)$", properties, re.M)
    if not match:
        raise ValueError("Expected a numeric release version in library.properties")
    version = match[1]
    bundle = Path("release")
    digests = verify(bundle, version, sha)
    if api("git/ref/heads/main")["object"]["sha"] != sha:
        print("Superseded by a newer main push. Skipping publication.")
        return
    tag, exists = select_tag(version, sha, run)
    url = f"https://github.com/{os.environ['GITHUB_REPOSITORY']}"
    if not exists:
        draft = prepare_draft(tag, sha, url)
        gh("release", "upload", tag, "--clobber", *(str(bundle / n) for n in sorted(digests)))
        path = f"releases/{draft['id']}"
        uploaded = api(path)
        assets = {a["name"]: a["digest"] for a in uploaded["assets"]}
        if (not uploaded["draft"] or uploaded["target_commitish"] != sha or uploaded["tag_name"] != tag
                or assets != {name: f"sha256:{digest}" for name, digest in digests.items()}):
            raise ValueError("Draft metadata or uploaded checksums differ from the verified bundle")
        if api("git/ref/heads/main")["object"]["sha"] != sha:
            print("A newer commit arrived during upload. Leaving the draft unpublished.")
            return
        api(path, "PATCH", draft=False, make_latest="true")

    # A re-run must validate the public files without replacing any of them.
    if api(f"git/ref/tags/{tag}")["object"]["sha"] != sha:
        raise ValueError("Published tag points to a different revision")
    with tempfile.TemporaryDirectory() as tmp:
        gh("release", "download", tag, "--dir", tmp)
        downloaded = verify(Path(tmp), version, sha)
        if not exists and downloaded != digests:
            raise ValueError("Downloads differ from the uploaded bundle")
    with Path(os.environ["GITHUB_STEP_SUMMARY"]).open("a") as report:
        print(f"Verified all ten downloads for [{tag}]({url}/releases/tag/{tag}).", file=report)


if __name__ == "__main__":
    main()
