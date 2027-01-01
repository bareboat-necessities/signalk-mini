#!/usr/bin/env bash
set -euo pipefail
sketch=signalk-$1
version=$(sed -n 's/^version=//p' library.properties)
name=$sketch-$version
libs=(--library .)
for module in async-event-loop data-model nmea0183 seatalk ubx n2k; do
    libs+=(--library "modules/$module")
done
mkdir -p dist
arduino-cli compile --jobs 3 --fqbn esp32:esp32:esp32s3:PartitionScheme=min_spiffs \
    "${libs[@]}" --output-dir build-firmware "mcu/$sketch" 2>&1 | tee compile.log
test -s "build-firmware/$sketch.ino.bin"
cp "build-firmware/$sketch.ino.bin" "dist/$name.bin"
(cd dist && sha256sum "$name.bin" > "$name.bin.sha256")
{
    echo "### $name • $(git rev-parse HEAD)"
    echo "Compiled ESP32-S3 application, hardware untested"
    arduino-cli version
    find ~/.arduino15/packages/esp32/tools -name xtensa-esp32s3-elf-g++ -exec {} --version \;
    grep 'Sketch uses' compile.log
    grep 'Global variables use' compile.log
    wc -c "dist/$name.bin"
} >> "${GITHUB_STEP_SUMMARY:-/dev/stdout}"
if [[ -n ${GITHUB_OUTPUT:-} ]]; then echo "name=$name" >> "$GITHUB_OUTPUT"; fi
