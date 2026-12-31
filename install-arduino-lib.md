# Installation for Arduino IDE

```bash

cp -r signalk-mini/ /cygdrive/c/Users/$USER_ID/Documents/Arduino/libraries/
cp -r signalk-mini/modules/*/src/ /cygdrive/c/Users/$USER_ID/Documents/Arduino/libraries/signalk-mini/

```

Sending "subscribe-all"

```
socat -d -d STDIO TCP:192.168.x.x:20223
{"subscribe":"all"}

```

### ESP32-S3 flash layout

With the ESP32 4.x core, select **Minimal SPIFFS** (two OTA app slots of
about 1.9 MB each on 4 MB flash) for the example sketches. CI uses
`esp32:esp32:esp32s3:PartitionScheme=min_spiffs`. The AtomS3R sketch with
M5Unified exceeds the default 1.25 MiB app slot. Back up any filesystem data
before changing an existing device's partition layout.
