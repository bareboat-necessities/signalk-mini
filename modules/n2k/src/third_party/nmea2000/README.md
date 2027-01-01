# NMEA2000 library

Unmodified sources of https://github.com/ttlappalainen/NMEA2000, version 4.25.1,
commit `eecaea54bbbac0641d88d565f31ac9b9675cb0dd`, MIT license (see `LICENSE`).

The project has no release tags and is not in the Arduino Library Manager, so a
copy is kept here. Not copied: `NMEA2000_CAN.h`, which selects separate CAN
driver libraries, `Seasmart.*`, which MSVC rejects and we do not use, and the
upstream `CMakeLists.txt`.

To update, replace these files with those of a newer commit and change the
version above. Do not edit them: what a compiler needs is set up in
`../../n2k/library.hpp` and `CMakeLists.txt`.

The library never frees the memory of a `tNMEA2000` node. `n2k::FrameAssembler`
in `../../n2k/can_frames.hpp` does so for a listening node. Create any other node
once and keep it for the life of the program.
