# relish-xnu-sm8150

XNU for Qualcomm SM8150 (Snapdragon 855/855+) phones, part of [Project Relish](https://github.com/project-relish/relish).

- Commit 1 is Apple's xnu-12377.121.6 exactly as released (APSL-2.0). Everything after it is the port.
- One tree builds both kernels: iOS 27.2 and macOS 27 (`XNU_TARGET_OS_OSX`). Board config `SWEET`
  (`config/MASTER.arm64.sweet`, `.MacOSX`).
- Built by the scripts in the relish repo (`scripts/macos/mkmacos27kernel.sh` for macOS).

## Licences

- **Apple's files** (everything in commit 1, and files that carry an Apple copyright header, such as
  `bsd/sweet_hfs` from Apple's hfs, `bsd/pthread/sweet_libpthread` from libpthread and `iokit/IOStorageFamily`):
  APSL-2.0, see `APPLE_LICENSE`. Changes the port made inside them are under the APSL too, as it requires.
- **`EXTERNAL_HEADERS/TrustCache`**: Apple's libTrustCache headers as published in Apple's open-source xnu
  (xnu-8796.101.5, `EXTERNAL_HEADERS/TrustCache`), APSL-2.0. `EXTERNAL_HEADERS/CoreEntitlements/V2` are our own
  stand-ins (MIT).
- **Files the port added** without an Apple header (`sweet_*`, `redwood_*`, `flame_*`, `Sweet*`, `Redwood*`, ...):
  MIT, see `LICENSE-RELISH.txt`.
- **Third-party code:** `libkern/crypto/sweet_bearssl` is BearSSL (MIT, its own `LICENSE.txt`).
- **No GPL code is in this tree** (the APSL cannot be combined with it). Hardware facts (register addresses and
  values, clock and pin numbers, command sequences) were learned from the phones' Linux kernels and are written
  here as our own code; no Linux source was copied.
