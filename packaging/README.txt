SignalK Mini server 0.1.0

Edit signalk-mini.conf before use. Choose a stable vessel identity and
restrict the listeners to a trusted network. The example listens on all
interfaces for NMEA UDP 10110, Signal K TCP 20223 and HTTP/WebSocket 3001.
These interfaces are unauthenticated.

On Debian 13 (glibc 2.41 or later, matching architecture) install
libconfig11 libevent-2.1-7t64 libstdc++6 libgcc-s1 and run
  ./signalk-mini --config ./signalk-mini.conf

On Windows x64 keep all DLLs next to the executable and run in PowerShell
  .\signalk-mini.exe --config .\signalk-mini.conf
Serial devices can use COM3 or COM10. Use Ctrl+C for a graceful stop.
Without --config the Windows daemon reads or creates
%APPDATA%\.signalk-mini\signalk-mini.conf.

Signal K Mini is licensed under the MIT License. See native.md for
third-party licensing information.
