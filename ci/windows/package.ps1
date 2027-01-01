$ErrorActionPreference = "Stop"
$PSNativeCommandUseErrorActionPreference = $true
$version = ((Get-Content library.properties | Select-String '^version=') -split '=')[1]
$name = "signalk-mini-$version-windows-amd64"
$stage = "$PWD/build-stage"
$prefix = "$PWD/build-release/vcpkg_installed/x64-windows"
$baseline = (Get-Content ci/windows/vcpkg.json -Raw | ConvertFrom-Json)."builtin-baseline"
git -C $env:VCPKG_INSTALLATION_ROOT fetch origin $baseline
git -C $env:VCPKG_INSTALLATION_ROOT checkout --detach $baseline
& "$env:VCPKG_INSTALLATION_ROOT/bootstrap-vcpkg.bat" -disableMetrics
cmake --preset release "-DCMAKE_TOOLCHAIN_FILE=$env:VCPKG_INSTALLATION_ROOT/scripts/buildsystems/vcpkg.cmake" `
    "-DVCPKG_MANIFEST_DIR=$PWD/ci/windows" -DVCPKG_MANIFEST_MODE=ON -DVCPKG_TARGET_TRIPLET=x64-windows
cmake --build build-release -j 3
cmake --install build-release --prefix $stage --component Runtime
New-Item -ItemType Directory -Force $stage, dist | Out-Null
Copy-Item build-release/signalk-mini.exe, build-release/*.dll, examples/linux/signalk-mini.conf, LICENSE, packaging/README.txt, docs/native.md $stage
Copy-Item build-release/_deps/arduinojson-src/LICENSE.txt "$stage/ArduinoJson.txt"
Copy-Item modules/n2k/src/third_party/nmea2000/LICENSE "$stage/NMEA2000.txt"
foreach ($lib in "libevent","libconfig") {
    Copy-Item "$prefix/share/$lib/copyright" "$stage/$lib.txt"
}
foreach ($pattern in "vcruntime*.dll","msvcp*.dll","*event*.dll","*config*.dll") {
    if (!(Test-Path "$stage/$pattern")) { throw "Missing $pattern" }
}
foreach ($file in Get-ChildItem $stage -Include *.exe,*.dll -Recurse) {
    $imports = dumpbin /dependents $file.FullName
    if ($imports -match 'msys-|cygwin') { throw "Non-native runtime in $file" }
}
Compress-Archive "$stage/*" "dist/$name.zip"
$hash = (Get-FileHash "dist/$name.zip").Hash.ToLowerInvariant()
"$hash  $name.zip" | Set-Content -Encoding ascii "dist/$name.zip.sha256"
$clean = Join-Path $env:TEMP "Signal K clean $([guid]::NewGuid())"
Expand-Archive "dist/$name.zip" $clean
$python = (Get-Command python.exe).Source
$env:PATH = "$env:SystemRoot\System32;$env:SystemRoot"
& $python tests/package_smoke.py "$clean/signalk-mini.exe" $version 2>&1 | Tee-Object smoke.log
if ($LASTEXITCODE) { throw "Smoke test failed" }
"$name • $env:GITHUB_SHA • MSVC $env:VCToolsVersion • $((Get-Item dist/$name.zip).Length) bytes • smoke passed" >> $env:GITHUB_STEP_SUMMARY
"name=$name" >> $env:GITHUB_OUTPUT
