#!/usr/bin/env bash
set -euo pipefail
release=24.10.5
read -r target arch profile sdk_hash image_hash < <(awk -v t="$1" '$1==t' packaging/openwrt/targets)
repo=$PWD
work=$PWD/build-router
cache=$PWD/build-downloads
mkdir -p "$cache" "$work" dist
base=https://downloads.openwrt.org/releases/$release/targets/$target
version=$(sed -n 's/^version=//p' library.properties)

unpack() {
    local url=$1 hash=$2 dest=$3 path=$cache/${1##*/}
    if [[ ! -s $path ]]; then curl -fL --retry 4 "$url" -o "$path"; fi
    echo "$hash  $path" | sha256sum -c -
    mkdir -p "$dest"
    tar -xf "$path" --strip-components=1 -C "$dest"
}
unpack "$base/openwrt-sdk-$release-${target//\//-}_gcc-13.3.0_musl.Linux-x86_64.tar.zst" "$sdk_hash" "$work/sdk"
unpack "$base/openwrt-imagebuilder-$release-${target//\//-}.Linux-x86_64.tar.zst" "$image_hash" "$work/ib"
package=$work/sdk/package/signalk-mini
cp -r packaging/openwrt "$package"
mkdir "$package/source"
cp -r CMakeLists.txt cmake linux modules src examples docs "$package/source/"
unpack https://codeload.github.com/bblanchon/ArduinoJson/tar.gz/refs/tags/v7.4.3 \
    a2a8a277fc3cd0404499199bf1468682ea3688f354be0eaf6af8648366911257 "$package/source/ArduinoJson"

cd "$work/sdk"
# Only the release base and packages feeds provide our two native libraries.
cat > feeds.conf <<FEEDS
src-git base https://github.com/openwrt/openwrt.git;v$release
src-git packages https://github.com/openwrt/packages.git^953b6d47b4e9f0ad3c39547c6d3f9a828f10e206
FEEDS
./scripts/feeds update base packages
./scripts/feeds install libevent2 libconfig
cat > .config <<'CONFIG'
CONFIG_ALL_NONSHARED=n
CONFIG_ALL_KMODS=n
CONFIG_ALL=n
CONFIG_PACKAGE_signalk-mini=m
CONFIG_SIGNED_PACKAGES=n
CONFIG
make defconfig
make -j3 package/feeds/base/libevent2/compile package/feeds/packages/libconfig/compile V=s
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
coverage="cross-compiled and installed offline"
if [[ $arch == x86_64 ]]; then
    mkdir -p files/etc
    cp "$repo/tests/package_smoke.py" files/smoke.py
    cat > files/etc/rc.local <<GUEST
#!/bin/sh
exec >/dev/console 2>&1
sleep 3
pid=\$(pidof signalk-mini) || exit 1
echo "Idle procd daemon"
grep VmRSS /proc/\$pid/status
/etc/init.d/signalk-mini stop
python3 /smoke.py /usr/bin/signalk-mini $version && echo MINI_SMOKE_OK
poweroff -f
GUEST
    chmod +x files/etc/rc.local
    make image PROFILE="$profile" PACKAGES="signalk-mini python3" FILES="$PWD/files" ROOTFS_PARTSIZE=256
    gzip -dc bin/targets/x86/64/*generic-ext4-combined.img.gz > disk.img
    timeout 180 qemu-system-x86_64 -m 512 -nographic -no-reboot -nic none \
        -drive file=disk.img,format=raw,if=virtio |& tee boot.log
    grep -q MINI_SMOKE_OK boot.log
    coverage="installed and smoke tested in QEMU"
    grep VmRSS boot.log >> "${GITHUB_STEP_SUMMARY:-/dev/stdout}"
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
