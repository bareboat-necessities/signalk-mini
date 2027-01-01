#!/usr/bin/env bash
# Run inside a native Trixie build container.
set -euo pipefail
umask 022
arch=$(dpkg --print-architecture)
version=$(sed -n 's/^version=//p' library.properties)
name=signalk-mini-$version-linux-$arch
if [[ -z ${JSON_SOURCE:-} ]]; then
    apt-get update
    apt-get install -y --no-install-recommends ca-certificates git cmake ninja-build g++ pkg-config libevent-dev libconfig-dev ccache
    JSON_SOURCE=$PWD/build-json
    if [[ ! -d build-json ]]; then
        git clone --depth 1 -b v7.4.3 https://github.com/bblanchon/ArduinoJson.git build-json
    fi
    git config --global --add safe.directory "$JSON_SOURCE"
    test "$(git -C build-json rev-parse HEAD)" = 77771d3c07668e01d8f52acb03910c1110bb373f
fi
export CCACHE_DIR=$PWD/build-cache
cmake --preset release -DCMAKE_CXX_COMPILER_LAUNCHER=ccache -DFETCHCONTENT_SOURCE_DIR_ARDUINOJSON="$JSON_SOURCE"
cmake --build build-release -j3
mkdir -p dist
stage=$(mktemp -d)
root=$stage/deb
docs=$root/usr/share/doc/signalk-mini
mkdir -p "$root"/{DEBIAN,etc/signalk-mini,usr/bin,usr/lib/systemd/system} "$docs" "$stage/$name"
install -s build-release/signalk-mini "$stage/$name/signalk-mini"
cp LICENSE packaging/README.txt docs/native.md examples/linux/signalk-mini.conf "$stage/$name/"
cp "$JSON_SOURCE/LICENSE.txt" "$stage/$name/ArduinoJson.txt"
cp modules/n2k/src/third_party/nmea2000/LICENSE "$stage/$name/NMEA2000.txt"
for package in libevent-2.1-7t64 libconfig11; do
    cp "/usr/share/doc/$package/copyright" "$stage/$name/$package.txt"
done
tar -C "$stage" -czf "dist/$name.tar.gz" "$name"
cp "$stage/$name/signalk-mini" "$root/usr/bin/"
cp "$stage/$name/"{*.txt,*.md,*.conf} "$docs/"
cp LICENSE "$docs/copyright"
cp examples/linux/signalk-mini.conf "$root/etc/signalk-mini/"
cp packaging/signalk-mini.service "$root/usr/lib/systemd/system/"
echo /etc/signalk-mini/signalk-mini.conf > "$root/DEBIAN/conffiles"
cat > "$root/DEBIAN/control" <<CONTROL
Package: signalk-mini
Version: $version-1
Architecture: $arch
Maintainer: Bareboat Necessities <mgrouch@users.noreply.github.com>
Section: net
Priority: optional
Depends: libc6 (>= 2.41), libconfig11, libevent-2.1-7t64, libstdc++6 (>= 14), libgcc-s1
Description: Lightweight Signal K server for marine instruments
CONTROL
cat > "$root/DEBIAN/prerm" <<'SCRIPT'
#!/bin/sh
set -e
if [ "$1" = remove ] && [ -d /run/systemd/system ]; then
    systemctl disable --now signalk-mini.service
fi
SCRIPT
cat > "$root/DEBIAN/postinst" <<'SCRIPT'
#!/bin/sh
set -e
if [ "$1" = configure ] && [ -d /run/systemd/system ]; then
    systemctl daemon-reload
    systemctl try-restart signalk-mini.service
fi
SCRIPT
chmod 755 "$root/DEBIAN/"{prerm,postinst}
dpkg-deb --root-owner-group --build "$root" "dist/signalk-mini_${version}-1_$arch.deb"
(cd dist && for file in *.tar.gz *.deb; do sha256sum "$file" > "$file.sha256"; done)
g++ --version | head -1 > build-release/compiler.txt
