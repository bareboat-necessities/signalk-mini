"""Exercise the client and both C++20 consumption modes on native runners."""
from pathlib import Path
import os
import subprocess


def run(*args):
    subprocess.run(args, check=True)


prefix = Path("build-client-sdk").resolve()
options = ["-G", "Ninja", "-DSIGNALK_MINI_CLIENT=ON", "-DCMAKE_BUILD_TYPE=Release"]
if os.name == "nt":
    root = Path(os.environ["VCPKG_INSTALLATION_ROOT"])
    options += [f"-DCMAKE_TOOLCHAIN_FILE={root}/scripts/buildsystems/vcpkg.cmake",
                f"-DVCPKG_MANIFEST_DIR={Path('ci/windows').resolve()}",
                "-DVCPKG_MANIFEST_FEATURES=client", "-DVCPKG_TARGET_TRIPLET=x64-windows",
                f"-DVCPKG_INSTALLED_DIR={Path('build-client-vcpkg').resolve()}"]


def build(source, directory, *extra):
    run("cmake", "-S", source, "-B", directory, *options, *extra)
    run("cmake", "--build", directory, "--parallel", "3")
    run("ctest", "--test-dir", directory, "--no-tests=error", "--output-on-failure")


build(".", "build-client", "-DSIGNALK_MINI_DAEMON=OFF")
run("cmake", "--install", "build-client", "--prefix", prefix)
build("examples/native", "build-client-installed", f"-DCMAKE_PREFIX_PATH={prefix}")
build("examples/native", "build-client-source", f"-DMINI_SOURCE={Path.cwd()}",
      f"-DFETCHCONTENT_SOURCE_DIR_ARDUINOJSON={Path('build-client/_deps/arduinojson-src').resolve()}")
