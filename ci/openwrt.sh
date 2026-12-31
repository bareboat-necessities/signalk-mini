#!/usr/bin/env bash
set -euo pipefail
release=24.10.5
read -r target arch profile sdk_hash image_hash < <(awk -v t="$1" '$1==t' packaging/openwrt/targets)
repo=$PWD
work=$PWD/build-router
cache=$PWD/build-downloads
mkdir -p "$cache" "$work" dist
base=https://downloads.openwrt.org/releases/$release/targets/$target
mirror=https://mirror.math.princeton.edu/pub/openwrt/releases/$release/targets/$target
version=$(sed -n 's/^version=//p' library.properties)

unpack() {
    local url=$1 hash=$2 dest=$3 path=$cache/${1##*/}
    if [[ ! -s $path ]]; then
        curl -fsSL --connect-timeout 15 --max-time 180 "${url/#$base/$mirror}" -o "$path" ||
            curl -fsSL --retry 2 --max-time 240 "$url" -o "$path"
    fi
    echo "$hash  $path" | sha256sum -c -
    mkdir -p "$dest"
    tar -xf "$path" --strip-components=1 -C "$dest"
}
# These are the complete library recipes at the commits in the release
# feeds. Indexing every package and target costs minutes in a fresh SDK.
recipe() {
    local project=$1 source=$2 dest=$3 hash=$4
    local path=$cache/$(basename "$dest")-$hash
    if [[ ! -s $path ]]; then
        curl --retry 3 -fsSL "https://raw.githubusercontent.com/openwrt/$project/$source" -o "$path"
    fi
    echo "$hash  $path" | sha256sum -c -
    install -Dm644 "$path" "$work/sdk/package/$dest"
}

if [[ ${2:-all} != build ]]; then
    unpack "$base/openwrt-sdk-$release-${target//\//-}_gcc-13.3.0_musl.Linux-x86_64.tar.zst" "$sdk_hash" "$work/sdk"
    unpack "$base/openwrt-imagebuilder-$release-${target//\//-}.Linux-x86_64.tar.zst" "$image_hash" "$work/ib"
    package=$work/sdk/package/signalk-mini
    cp -r packaging/openwrt "$package"
    mkdir "$package/source"
    cp -r LICENSE CMakeLists.txt cmake linux modules src examples docs "$package/source/"
    unpack https://codeload.github.com/bblanchon/ArduinoJson/tar.gz/refs/tags/v7.4.3 \
        a2a8a277fc3cd0404499199bf1468682ea3688f354be0eaf6af8648366911257 "$package/source/ArduinoJson"
    event=openwrt/4f7e6e554be2aef6a55be36f9f954d56705eb2ee/package/libs/libevent2
    recipe "$event" Makefile libevent2/Makefile 4695ce86c7a2bcb2a0676ebc1951746b1faa7f59b97a68f821e22e4cd5b610f1
    recipe "$event" patches/001-relative-cmake.patch libevent2/patches/001-relative-cmake.patch 17797de7a915f721b78c9d522c9d12999267e97dc73983cb71af236b9d1dbc2b
    recipe packages/953b6d47b4e9f0ad3c39547c6d3f9a828f10e206/libs/libconfig Makefile libconfig/Makefile fc4f6db4b71c277d3097b1a9fdbe1d9f911bab070756925dcc1cfdd1571d0635
fi
if [[ ${2:-all} == prepare ]]; then exit 0; fi

cd "$work/sdk"
cat > .config <<'CONFIG'
CONFIG_ALL_NONSHARED=n
CONFIG_ALL_KMODS=n
CONFIG_ALL=n
CONFIG_PACKAGE_signalk-mini=m
CONFIG_SIGNED_PACKAGES=n
CONFIG
make defconfig
make -j3 package/libevent2/compile package/libconfig/compile V=s
make -j3 package/signalk-mini/compile V=s
ipk=$(find bin -name "signalk-mini_${version}-r1_$arch.ipk" -print -quit)
test -s "$ipk"
cp "$ipk" "$repo/dist/"
cp "$ipk" "$work/ib/packages/"
mkdir "$work/inspect"
tar xzf "$ipk" -C "$work/inspect"
cd "$work/inspect"
tar xzf control.tar.gz
tar xzf data.tar.gz
cat control
grep -Fx "Architecture: $arch" control
for dep in libconfig11 libevent2-7 libstdcpp; do grep '^Depends:' control | grep -F "$dep"; done
test -x etc/init.d/signalk-mini
test -s etc/signalk-mini/signalk-mini.conf
readelf -hld usr/bin/signalk-mini > elf.txt
grep 'ld-musl-' elf.txt
if grep -E 'RPATH|RUNPATH|libc.so.6|libasan|libtsan' elf.txt; then exit 1; fi
case $arch in
    x86_64) grep 'Machine:.*X86-64' elf.txt ;;
    aarch64*) grep 'Machine:.*AArch64' elf.txt ;;
    mipsel*) grep 'Machine:.*MIPS' elf.txt; grep 'little endian' elf.txt ;;
esac
cd "$work/ib"
# Keep opkg signature and package hash validation enabled. Fetch the
# release feeds from the same mirror as the large SDK archives.
sed -i 's|https://downloads.openwrt.org/|https://mirror.math.princeton.edu/pub/openwrt/|g' repositories.conf
coverage="cross-compiled and installed offline"
if [[ $arch == x86_64 ]]; then
    mkdir -p files/etc
    cp "$repo/tests/package_smoke.py" files/smoke.py
    cat > files/etc/rc.local <<GUEST
#!/bin/sh
exec >/dev/console 2>&1
trap 'poweroff -f' EXIT
echo "Checking the procd service before the loopback fixture"
sleep 3
pid=\$(pidof signalk-mini) || exit 1
echo "Idle procd daemon"
grep VmRSS /proc/\$pid/status || exit 1
/etc/init.d/signalk-mini stop
python3 /smoke.py /usr/bin/signalk-mini $version && echo MINI_SMOKE_OK
GUEST
    chmod +x files/etc/rc.local
    make image PROFILE="$profile" PACKAGES="signalk-mini python3" FILES="$PWD/files" ROOTFS_PARTSIZE=256
    # fwtool appends OpenWrt metadata after the gzip member. Validate the
    # member (including CRC) without treating that trailer as a second stream.
    python3 - bin/targets/x86/64/*generic-ext4-combined.img.gz <<'PYTHON'
from pathlib import Path
import sys
import zlib

image, = sys.argv[1:]
Path("disk.img").write_bytes(zlib.decompress(Path(image).read_bytes(), wbits=31))
PYTHON
    timeout -k 10 180 qemu-system-x86_64 -m 512 -nographic -no-reboot -nic none \
        -drive file=disk.img,format=raw,if=virtio |& tee boot.log
    grep -aq MINI_SMOKE_OK boot.log
    coverage="installed and smoke tested in QEMU"
    grep -a VmRSS boot.log >> "${GITHUB_STEP_SUMMARY:-/dev/stdout}"
else
    make manifest PROFILE="$profile" PACKAGES=signalk-mini | tee manifest
    grep '^signalk-mini ' manifest
fi
cd "$repo/dist"
for file in *.ipk; do sha256sum "$file" > "$file.sha256"; done
{
    echo "OpenWrt $release $target $arch • ${GITHUB_SHA:-local} • GCC 13.3.0 musl • $coverage"
    grep Installed-Size "$work/inspect/control"
    wc -c *.ipk
} >> "${GITHUB_STEP_SUMMARY:-/dev/stdout}"
echo "name=signalk-mini-$version-openwrt-$release-$arch" >> "${GITHUB_OUTPUT:-/dev/stdout}"
