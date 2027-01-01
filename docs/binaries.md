# Downloading and verifying Signal K Mini

Download your package and `SHA256SUMS` from the **same**
[release](https://github.com/bareboat-necessities/signalk-mini/releases/latest).
Run `sha256sum -c SHA256SUMS --ignore-missing` in the download directory
or compare `Get-FileHash NAME` with the matching line on Windows.
`REVISION` identifies the tested commit. Package filenames can repeat
across builds of one version.

For a PR or manual build, open [Actions](https://github.com/bareboat-necessities/signalk-mini/actions)
and download the artifact from the run summary while signed in.
Unzip the wrapper and use `sha256sum -c NAME.sha256`. These artifacts expire.
See [source and licensing](native.md#source-and-licensing) for the MIT
license and third-party terms.

The example exposes unauthenticated TCP 20223, HTTP/WebSocket 3001 and UDP
10110 on all interfaces. Set a vessel identity, restrict the bind addresses
and inspect the enabled connectors before starting. Use --help, --version
or --config PATH. Check /signalk/v1/api/ on the HTTP port.

## Debian and Linux

[Linux packages](https://github.com/bareboat-necessities/signalk-mini/actions/workflows/linux.yml)
provides one artifact per native Trixie runner, containing both a .deb
and a tar.gz with the same stripped binary. Match `dpkg --print-architecture`
(amd64 or arm64). Raspberry Pi 4 and 5 require 64-bit Trixie userland
for arm64. The native arm64 CI runner does not test Pi hardware.

```sh
sudo apt install ./signalk-mini_0.4.0-1_arm64.deb
sudoedit /etc/signalk-mini/signalk-mini.conf
sudo systemctl enable --now signalk-mini
journalctl -u signalk-mini
```

Upgrade with apt install on the new file. dpkg tracks local configuration
edits. Restart after editing with systemctl restart signalk-mini. Remove
with apt remove signalk-mini or purge to delete the packaged configuration.
The service uses a dynamic user with dialout access. CI exercises the
installed executable in a container without a running systemd.

For archives use glibc 2.41 or later with Trixie-compatible libconfig11,
libevent-2.1-7t64, libstdc++6 (GCC 14 or newer) and libgcc-s1. Extract with
`tar xzf NAME.tar.gz`, enter the directory and run
`./signalk-mini --config ./signalk-mini.conf`. Keep your config separately
when replacing or deleting an archive installation.

Reproduce on each native host with Docker, starting in a clean checkout.

```sh
docker run --rm -v "$PWD:/src" -w /src debian:trixie bash ci/linux.sh
docker run --rm -v "$PWD/dist:/dist:ro" -v "$PWD/tests/package_smoke.py:/smoke.py:ro" \
  -v "$PWD/ci/verify-linux.sh:/verify.sh:ro" debian:trixie bash /verify.sh amd64
```

## Windows

Extract the [MSVC x64 ZIP](https://github.com/bareboat-necessities/signalk-mini/actions/workflows/windows.yml)
on Windows x64 with its DLLs. From PowerShell run
`.\\signalk-mini.exe --config .\\signalk-mini.conf`. Without an explicit
path the program reads or creates %APPDATA%\\.signalk-mini\\signalk-mini.conf.
Use COM3 or COM10 as the serial device, with baud in the serial section.
Ctrl+C stops the daemon. Save the config before replacing or deleting the
folder. CI uses Windows Server 2022, a clean PATH and a directory containing
spaces. No COM hardware is exercised.

To reproduce use a disposable x64 Visual Studio 2022 developer shell
with PowerShell 7, Ninja, CMake, Git and Python 3. Set VCPKG_INSTALLATION_ROOT
to a dedicated vcpkg checkout (the script checks out its pinned revision),
and set GITHUB_STEP_SUMMARY and GITHUB_OUTPUT to temporary file paths.
Run `./ci/windows/package.ps1`.

## ESP32-S3

[Firmware](https://github.com/bareboat-necessities/signalk-mini/actions/workflows/esp32.yml)
builds separate AtomS3R and ESP32-S3 application binaries. Select the
matching board. These are application partitions for the min_spiffs
layout, not merged flash images. Use the Arduino CLI and versions in the
workflow, then run `bash ci/firmware.sh atoms3r` or
`bash ci/firmware.sh esp32s3`. Flash/RAM figures are compiler reports.
Neither sketch has a hardware test in CI. NMEA 2000 is off in these
binaries; the [README](../README.md#nmea-2000-on-esp32) says how to build
a sketch with it.

## CI and release controls

Core, runtime, firmware, Linux, Windows and router workflows run in
parallel on PRs and pushes to main, or separately by manual dispatch.
Use the **full-matrix** PR label for all routers. See
[runtime checks](runtime-checks.md) for **stress** and **memcheck**.
Require both ESP32 checks, strict Linux, the three native consumers,
both sanitizers, both Trixie builds, MSVC and Router (x86/64) in branch
rules. Optional hardware and label-only checks should stay optional.

Every push to `main` runs the six workflows once under **Release**.
After all checks pass, assembly verifies the ten files against their
individual SHA-256 checksums. Only the current head of the upstream
`main` branch can publish. The first build of a new version in
`library.properties` gets a tag such as `v0.4.0`. Further commits with
that version get `v0.4.0+build.N`, where N is the Release run number.
The package version stays unchanged until the next version bump.

Only the publish job gets write access. It checks the draft uploads,
publishes the tag and release together, then downloads and verifies the
public assets. Retry the failed job to resume its draft or recheck a public
release. A newer push can reuse an unfinished draft from this workflow
if the plain version tag is still available. Published assets are never
replaced. PRs and manual runs are read-only. Dispatch **Release** for a full build and assembly dry run.

The maintainer confirmed redistribution of the bundled dependencies
and runtimes for the Signal K Mini binary releases on 2027-01-01.
Retain third-party notices and review changes to bundled dependencies.
See [client integration](native.md#client-integration-and-redistribution-review)
for separate guidance on embedding Mini in another product.

To measure one event, run `python3 ci/timings.py RUN_ID ...` with all
required workflow run IDs for the revision. The output gives first and
last successful job completion from earliest workflow creation, slowest
job duration and summed unrounded runner minutes. Include queueing for
wall time. Exclude optional reports and cancelled attempts. Compare
matching workloads and inspect cache steps before attributing a change
to caching.

## OpenWrt

The [router workflow](https://github.com/bareboat-necessities/signalk-mini/actions/workflows/openwrt.yml)
uses official OpenWrt 24.10.5 musl SDKs (GCC 13.3.0) and matching ImageBuilders.
[Targets and hashes](../packaging/openwrt/targets) pin the following IPKs.

| Target | opkg architecture | Verification |
|---|---|---|
| x86/64 | x86_64 | Offline install, procd start and smoke in QEMU |
| mediatek/filogic | aarch64_cortex-a53 | GL-MT3000 profile, offline install only |
| ramips/mt7621 | mipsel_24kc | Xiaomi Mi Router 4A Gigabit profile, offline install only |

Use `opkg print-architecture` to check compatibility. Copy the matching IPK
to /tmp on the router. Run `opkg update` then `opkg install /tmp/signalk-mini_*.ipk`.
The package needs libstdcpp, libevent2 and libconfig. Edit
/etc/signalk-mini/signalk-mini.conf, then run
`/etc/init.d/signalk-mini enable` and `/etc/init.d/signalk-mini restart`.
Upgrade by installing the newer IPK. The config is a conffile. Stop and
disable the service before `opkg remove signalk-mini`. Check available space
and memory before deploying. Physical router idle usage is unmeasured.

On a fresh Ubuntu 24.04 x86_64 checkout install the dependencies listed in
openwrt.yml and run `bash ci/openwrt.sh x86/64` as a regular user. Replace
the target with either other row for cross-compilation. The package
Makefile expects a source subdirectory with the project sources and
ArduinoJson 7.4.3, prepared by the script. The SDK builds and stages both
target libraries before configuring the daemon offline. ImageBuilder
resolves dependencies using the release feeds. The x86 test image includes
Python for testing only. It is not a distribution artifact.
