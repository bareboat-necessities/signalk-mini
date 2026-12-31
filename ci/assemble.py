"""Verify the exact set of distribution files from one Actions run."""
import hashlib
from pathlib import Path
import shutil
import sys


def expected(version):
    for arch in ("amd64", "arm64"):
        yield f"signalk-mini-{version}-linux-{arch}.tar.gz"
        yield f"signalk-mini_{version}-1_{arch}.deb"
    yield f"signalk-mini-{version}-windows-amd64.zip"
    for board in ("atoms3r", "esp32s3"):
        yield f"signalk-{board}-{version}.bin"
    for arch in ("x86_64", "aarch64_cortex-a53", "mipsel_24kc"):
        yield f"signalk-mini_{version}-r1_{arch}.ipk"


def assemble(source, output, version, commit):
    files = list(expected(version))
    names = set(files) | {f + ".sha256" for f in files}
    inputs = [path for path in source.rglob("*") if path.is_file()]
    if sorted(path.name for path in inputs) != sorted(names):
        raise ValueError(f"Unexpected, duplicate or missing artifacts. Expected {sorted(names)}, got {inputs}")
    output.mkdir()
    with (output / "SHA256SUMS").open("w") as sums:
        for name in sorted(files):
            path = next(p for p in inputs if p.name == name)
            digest = hashlib.sha256(path.read_bytes()).hexdigest()
            check = path.with_name(name + ".sha256").read_text().strip()
            if not path.stat().st_size or check != f"{digest}  {name}":
                raise ValueError(f"Empty or corrupt artifact {name}")
            print(check, file=sums)
            print(name, path.stat().st_size, digest)
            shutil.copyfile(path, output / name)
    (output / "REVISION").write_text(commit + "\n")
    shutil.copyfile(Path(__file__).resolve().parents[1] / "LICENSE", output / "LICENSE")


if __name__ == "__main__":
    assemble(Path("incoming"), Path("release"), sys.argv[1], sys.argv[2])
