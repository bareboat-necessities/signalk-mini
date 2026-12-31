#!/usr/bin/env bash
# Mount only dist and the verification scripts into a fresh trixie container.
set -euo pipefail
umask 022
cd /dist
for sum in *.sha256; do sha256sum -c "$sum"; done
arch=$(dpkg --print-architecture)
test "$arch" = "$1"
deb=$(realpath ./*.deb)
test "$(dpkg-deb -f "$deb" Architecture)" = "$arch"
version=$(dpkg-deb -f "$deb" Version)
cd /tmp
apt-get update
apt-get install -y --no-install-recommends python3 libconfig11 libevent-2.1-7t64 libstdc++6 libgcc-s1
tar xzf /dist/*-"$arch".tar.gz
binary=$(realpath signalk-*/signalk-mini)
python3 /smoke.py "$binary" "${version%-*}"
# Install an older revision built from the exact same payload, then upgrade.
dpkg-deb -R "$deb" old
sed -i "s/^Version:.*/Version: ${version%-*}-0/" old/DEBIAN/control
dpkg-deb -b old old.deb
apt-get install -y ./old.deb
conf=/etc/signalk-mini/signalk-mini.conf
echo '# local modification' >> "$conf"
cp "$conf" expected
apt-get install -y "$deb"
cmp expected "$conf"
cmp "$binary" /usr/bin/signalk-mini
test -s /usr/lib/systemd/system/signalk-mini.service
python3 /smoke.py /usr/bin/signalk-mini "${version%-*}"
apt-get remove -y signalk-mini
test ! -e /usr/bin/signalk-mini
cmp expected "$conf"
