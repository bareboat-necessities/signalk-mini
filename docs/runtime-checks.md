# Runtime checks

Use a Trixie checkout with CMake, Ninja, GCC, Python 3, pkg-config,
libevent-dev, libconfig-dev and libcurl4-openssl-dev. Install valgrind
and libc6-dbg for Memcheck. Clone ArduinoJson v7.4.3 into build-json
or export JSON_SOURCE with the absolute source directory.

Run `bash ci/runtime.sh strict`, `bash ci/runtime.sh address-undefined`,
`bash ci/runtime.sh thread` or `bash ci/runtime.sh memcheck`.
The presets select separate trees. SIGNALK_MINI_SANITIZE=ON remains
an alias for address-undefined and conflicts with thread. Leave both
sanitizers off for distribution and Memcheck.

PRs run strict (including both WebSocket client fixtures), all ASan/UBSan
tests with leak detection, and the focused TSan suite. Use the **stress**
PR label, manual runtime dispatch or weekly run for ten extra iterations
of the focused tests. Set EXTENDED=true locally. Only the event loop
owner uses mutable model state. The handoff test transfers copies through
a mutex and exercises callback removal during dispatch. Loopback fixtures
exercise reconnects, slow clients and shutdown with open connections.

Use the **memcheck** label or dispatch Memcheck for RelWithDebInfo.
Download reports from the Actions run. Invalid accesses and definite
or indirect leaks fail the job. Inspect possible leaks in the full logs.
No suppressions are used.
